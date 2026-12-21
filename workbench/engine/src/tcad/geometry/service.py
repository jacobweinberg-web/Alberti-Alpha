"""Generation runs outside the CAD and verification pipelines."""

import hashlib
import json
import os
import re
import sqlite3
import tempfile
from contextlib import closing
from pathlib import Path

from . import glb
from .providers import Custom, Meshy, Tripo, _identifier, _prompt
from .transport import Transport

DRIVERS = {"meshy": Meshy, "tripo": Tripo, "custom": Custom}


class Generation:
    def __init__(self, provider: str, project: Path, *, name: str, max_jobs: int | None,
                 images: bool, endpoint: str | None = None):
        driver = DRIVERS[provider]
        if (provider == "custom") != (endpoint is not None) or endpoint == "":
            raise ValueError("Only custom providers require and accept an endpoint")
        if not project.is_absolute() or not project.is_dir():
            raise ValueError("Select an existing project by absolute path")
        if not re.fullmatch(r"[a-zA-Z0-9_-]{1,60}", name):
            raise ValueError("Use letters, digits, hyphens or underscores for the account name")
        self.provider, self.name = provider, name
        self.project = project.resolve()
        self.images, self.max_jobs = images, max_jobs
        self.key_variable = f"ALBERTI_{provider.upper()}_KEY"
        key = os.getenv(self.key_variable)
        self.http = Transport(endpoint or driver.origin, key, asset_domain=driver.asset_domain)
        self.driver = driver(self.http.request)
        self.scope = json.dumps([provider, name, self.http.origin, os.path.normcase(str(self.project))])
        self.home = Path(os.environ.get("ALBERTI_HOME") or Path.home() / ".alberti")

    def _db(self):
        self.home.mkdir(parents=True, exist_ok=True)
        db = sqlite3.connect(self.home / "geometry.sqlite")
        db.execute("CREATE TABLE IF NOT EXISTS submissions(scope TEXT, operation TEXT, task TEXT, "
                   "created TEXT DEFAULT CURRENT_TIMESTAMP)")
        return db

    def inspect(self) -> dict[str, object]:
        with closing(self._db()) as db:
            used = db.execute("SELECT count(*) FROM submissions WHERE scope=?", (self.scope,)).fetchone()[0]
        return {"provider": self.provider, "account": self.name, "project": str(self.project),
                "origin": self.http.origin, "configured": self.provider == "custom" or bool(self.http.key),
                "capabilities": self.driver.capabilities, "format": "glb", "image_uploads": self.images,
                "prompt_limit": self.driver.prompt_limit, "attempts": used, "max_jobs": self.max_jobs,
                "cost": "Provider pricing applies. Credits reported when available."}

    def jobs(self) -> dict[str, object]:
        with closing(self._db()) as db:
            db.row_factory = sqlite3.Row
            rows = db.execute("SELECT operation,task,created FROM submissions WHERE scope=? ORDER BY rowid DESC LIMIT 50",
                              (self.scope,))
            return {"submissions": [dict(row) for row in rows]}

    def _ready(self):
        if self.provider != "custom" and not self.http.key:
            raise ValueError(f"Set {self.key_variable} as a sensitive server variable")

    def _known(self, task: str) -> str:
        self._ready()
        with closing(self._db()) as db:
            row = db.execute("SELECT operation FROM submissions WHERE scope=? AND task=?",
                             (self.scope, _identifier(task))).fetchone()
        if not row:
            raise ValueError("Unknown task for this project and provider account")
        return row[0]

    def _submit(self, operation: str, *args) -> dict:
        self._ready()
        # Reserve before the network call, across simultaneous MCP sessions and restarts.
        # Losing a response does not mean the provider did not charge for the task.
        with closing(self._db()) as db:
            with db:
                db.execute("BEGIN IMMEDIATE")
                used = db.execute("SELECT count(*) FROM submissions WHERE scope=?", (self.scope,)).fetchone()[0]
                if self.max_jobs is not None and used >= self.max_jobs:
                    raise ValueError("Submission allowance exhausted. Review the server's --max-jobs setting.")
                row = db.execute("INSERT INTO submissions(scope,operation) VALUES(?,?)",
                                 (self.scope, operation)).lastrowid
            task = getattr(self.driver, operation)(*args)
            with db:
                db.execute("UPDATE submissions SET task=? WHERE rowid=?", (task, row))
        return {"provider": self.provider, "account": self.name, "task": task, "operation": operation}

    def text(self, prompt: str) -> dict[str, object]:
        """Submit one text-to-GLB job. Sends the prompt to the provider and may spend credits."""
        return self._submit("text", _prompt(prompt, self.driver.prompt_limit))

    def image(self, filename: str) -> dict[str, object]:
        """Upload one approved PNG or JPEG from geometry/inputs and submit a job. May spend credits."""
        if not self.images:
            raise ValueError("Image uploads are disabled")
        folder = self.project / "geometry" / "inputs"
        path = folder / filename
        if (not filename or path.name != filename or ":" in filename or path.resolve() != path
                or not path.is_file() or path.stat().st_nlink != 1):
            raise ValueError("Choose a regular file directly inside geometry/inputs")
        limit = 20_000_000
        with path.open("rb") as stream:
            data = stream.read(limit + 1)
        if len(data) > limit:
            raise ValueError("Image exceeds 20 MB")
        if data.startswith(b"\x89PNG\r\n\x1a\n"):
            mime = "image/png"
        elif data.startswith(b"\xff\xd8\xff"):
            mime = "image/jpeg"
        else:
            raise ValueError("Expected a PNG or JPEG")
        return self._submit("image", mime, data)

    def refine(self, task: str, prompt: str) -> dict[str, object]:
        """Submit a new texture job for a completed model. Sends the prompt and may spend credits."""
        self._known(task)
        if self.driver.status(task).state != "succeeded":
            raise ValueError("Wait for a completed generation before refining")
        return self._submit("refine", task, _prompt(prompt, self.driver.prompt_limit))

    def status(self, task: str) -> dict[str, object]:
        """Check a task without submitting another one. Credits are provider-reported."""
        self._known(task)
        result = self.driver.status(task)
        return {"task": task, "state": result.state, "progress": result.progress, "credits": result.credits}

    def cancel(self, task: str) -> dict[str, object]:
        """Request remote cancellation on a compatible custom server. Refunds are not guaranteed."""
        self._known(task)
        if "cancel" not in self.driver.capabilities:
            raise ValueError("This provider does not offer cancellation")
        return {"task": task, "state": self.driver.cancel(task).state}

    def import_asset(self, task: str) -> dict[str, object]:
        """Save the completed GLB and provenance to the project as unverified reference geometry."""
        operation = self._known(task)
        root = self.project / "geometry"
        if root.resolve() != root:
            raise ValueError("The project's geometry directory must not be a link")
        target = root / f"{self.name}-{task}"
        if target.exists() or target.is_symlink():
            raise ValueError("Asset directory already exists. No files were replaced.")
        result = self.driver.status(task)
        if result.state != "succeeded" or not result.url:
            raise ValueError(f"Task is {result.state}. Only completed models can be imported.")
        data = self.http.download(result.url)
        glb.validate(data)
        if root.resolve() != root:
            raise ValueError("The project's geometry directory must not be a link")
        root.mkdir(exist_ok=True)
        manifest = {"provider": self.provider, "account": self.name, "task": task, "operation": operation,
                    "sha256": hashlib.sha256(data).hexdigest(), "credits": result.credits,
                    "status": "unverified", "physical_scale_verified": False, "engineering_verification": False}
        with tempfile.TemporaryDirectory(dir=root) as tmp:
            staging = Path(tmp) / "asset"
            staging.mkdir()
            (staging / "model.glb").write_bytes(data)
            (staging / "provenance.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
            if target.exists() or target.is_symlink():
                raise ValueError("Asset directory already exists. No files were replaced.")
            staging.rename(target)
        return {**manifest, "path": (target / "model.glb").as_posix()}
