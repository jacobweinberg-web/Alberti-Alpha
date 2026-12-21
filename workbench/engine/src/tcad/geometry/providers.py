"""Geometry wire formats. The caller owns credentials, HTTP and project files."""

import base64
import math
import re
from dataclasses import dataclass, field
from typing import Protocol


class Request(Protocol):
    def __call__(self, method: str, path: str, *, payload: dict | None = None,
                 upload: tuple[str, bytes] | None = None) -> dict: ...


@dataclass(frozen=True)
class Task:
    state: str
    url: str | None = field(default=None, repr=False)
    progress: int | None = None
    credits: float | None = None


def _identifier(value: object) -> str:
    if not isinstance(value, str) or not re.fullmatch(r"[A-Za-z0-9_-]{1,128}", value):
        raise ValueError("Invalid generation task identifier")
    return value


def _prompt(text: str, limit: int) -> str:
    if not isinstance(text, str) or not text.strip() or len(text) > limit:
        raise ValueError(f"Provide a nonempty prompt of at most {limit} characters")
    return text


def _object(value: object) -> dict:
    if not isinstance(value, dict):
        raise ValueError("Invalid generation provider response")
    return value


def _task(data: dict, states: dict[str, str], cost_key: str, *model_keys: str) -> Task:
    status = data.get("status")
    if not isinstance(status, str) or status not in states:
        raise ValueError("Unknown generation task status")
    state = states[status]
    progress = data.get("progress")
    if progress is not None and (type(progress) is not int or not 0 <= progress <= 100):
        raise ValueError("Invalid generation progress")
    credits = data.get(cost_key)
    if credits is not None and (type(credits) not in (float, int) or credits < 0
                                or isinstance(credits, float) and not math.isfinite(credits)):
        raise ValueError("Invalid generation credit amount")
    url = None
    if state == "succeeded":
        url = data.get("output")
        for key in model_keys:
            url = _object(url).get(key)
        if not isinstance(url, str) or not url.strip():
            raise ValueError("Generation provider returned no GLB")
    return Task(state, url, progress, credits)


class Meshy:
    origin = "https://api.meshy.ai"
    asset_domain = "meshy.ai"
    prompt_limit = 800
    capabilities = ("text", "image", "refine")
    _states = {"PENDING": "queued", "IN_PROGRESS": "running", "SUCCEEDED": "succeeded",
               "FAILED": "failed", "CANCELED": "cancelled"}

    def __init__(self, request: Request):
        self.request = request

    def _submit(self, operation: str, **fields) -> str:
        payload = {"target_formats": ["glb"], **fields}
        response = self.request("POST", f"/openapi/v2/{operation}", payload=payload)
        return _identifier(_object(response).get("id"))

    def text(self, prompt: str) -> str:
        return self._submit("text-to-3d", prompt=_prompt(prompt, self.prompt_limit), ai_model="meshy-7.5", should_texture=False)

    def image(self, mime: str, data: bytes) -> str:
        uri = f"data:{mime};base64,{base64.b64encode(data).decode('ascii')}"
        return self._submit("image-to-3d", image_url=uri, ai_model="meshy-7.5", should_texture=False)

    def refine(self, task_id: str, prompt: str) -> str:
        return self._submit("retexture", input_task_id=_identifier(task_id),
                            texture_prompt=_prompt(prompt, self.prompt_limit), texture_model="meshy-7")

    def status(self, task_id: str) -> Task:
        data = _object(self.request("GET", f"/openapi/v2/tasks/{_identifier(task_id)}"))
        if data.get("id", task_id) != task_id:
            raise ValueError("Meshy returned a different task")
        return _task(data, self._states, "consumed_credits", "model_urls", "glb")


class Tripo:
    origin = "https://openapi.tripo3d.ai"
    asset_domain = "tripo3d.ai"
    prompt_limit = 1024
    capabilities = ("text", "image", "refine")
    _states = {"queued": "queued", "running": "running", "success": "succeeded", "failed": "failed",
               "cancelled": "cancelled", "banned": "failed", "expired": "expired"}

    def __init__(self, request: Request):
        self.request = request

    def _data(self, method: str, path: str, **options) -> dict:
        response = _object(self.request(method, f"/v3/{path}", **options))
        if type(response.get("code")) is not int or response["code"] != 0:
            raise ValueError("Tripo rejected the request")
        return _object(response.get("data"))

    def _generate(self, operation: str, **fields) -> str:
        payload = {"model": "v3.1-20260211", "texture": False, "pbr": False, **fields}
        result = self._data("POST", f"generation/{operation}", payload=payload)
        return _identifier(result.get("task_id"))

    def text(self, prompt: str) -> str:
        return self._generate("text-to-model", prompt=_prompt(prompt, self.prompt_limit))

    def image(self, mime: str, data: bytes) -> str:
        token = self._data("POST", "files", upload=(mime, data)).get("file_token")
        if not isinstance(token, str) or not token.startswith("file_"):
            raise ValueError("Tripo returned no file token")
        return self._generate("image-to-model", input=token)

    def refine(self, task_id: str, prompt: str) -> str:
        payload = {"input": _identifier(task_id), "texture_prompt": {"text": _prompt(prompt, self.prompt_limit)}}
        return _identifier(self._data("POST", "models/texture", payload=payload).get("task_id"))

    def status(self, task_id: str) -> Task:
        data = self._data("GET", f"tasks/{_identifier(task_id)}")
        if data.get("task_id", task_id) != task_id:
            raise ValueError("Tripo returned a different task")
        if data.get("files_expired") is True:
            data = {**data, "status": "expired"}
        return _task(data, self._states, "credits_consumed", "model_url")


class Custom:
    """Small job protocol for local generators and other user-hosted adapters."""

    asset_domain = None
    prompt_limit = 4096
    capabilities = ("text", "image", "refine", "cancel")
    _states = {key: key for key in ("queued", "running", "succeeded", "cancelled", "failed", "expired")}

    def __init__(self, request: Request):
        self.request = request

    def _submit(self, **payload) -> str:
        return _identifier(self.request("POST", "/jobs", payload=payload).get("id"))

    def text(self, prompt: str) -> str:
        return self._submit(operation="text", prompt=_prompt(prompt, self.prompt_limit))

    def image(self, mime: str, data: bytes) -> str:
        return self._submit(operation="image", mime=mime, image_base64=base64.b64encode(data).decode("ascii"))

    def refine(self, task_id: str, prompt: str) -> str:
        return self._submit(operation="refine", source=_identifier(task_id), prompt=_prompt(prompt, self.prompt_limit))

    def status(self, task_id: str) -> Task:
        return _task(self.request("GET", f"/jobs/{_identifier(task_id)}"), self._states, "credits", "glb")

    def cancel(self, task_id: str) -> Task:
        return _task(self.request("POST", f"/jobs/{_identifier(task_id)}/cancel"), self._states, "credits", "glb")
