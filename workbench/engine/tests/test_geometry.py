import asyncio
import json
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import pytest

from test_geometry_glb import triangle

httpx = pytest.importorskip("httpx")
pytest.importorskip("mcp")
from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client

from tcad.geometry import server
from tcad.geometry.service import Generation


@pytest.fixture
def project(tmp_path, monkeypatch):
    monkeypatch.setenv("ALBERTI_HOME", str(tmp_path / "settings"))
    folder = tmp_path / "project"
    folder.mkdir()
    return folder


@pytest.mark.parametrize("provider", ["meshy", "tripo"])
def test_provider_job_lifecycle(project, provider, monkeypatch):
    monkeypatch.setenv(f"ALBERTI_{provider.upper()}_KEY", "fake-secret")
    service = Generation(provider, project, name="studio", max_jobs=3, images=True)
    calls = []
    url = f"https://cdn.{service.driver.asset_domain}/model.glb?signature=private"

    def respond(request):
        if str(request.url) == url:
            assert "authorization" not in request.headers
            return httpx.Response(200, content=triangle())
        assert request.headers["authorization"] == "Bearer fake-secret"
        assert str(request.url).startswith(service.driver.origin + "/")
        calls.append(request.url.path)
        if request.url.path == "/v3/files":
            assert b'name="file"' in request.content
            data = {"code": 0, "data": {"file_token": "file_xyz"}}
        elif request.method == "POST":
            body = json.loads(request.content)
            if provider == "meshy":
                if "image" in request.url.path:
                    assert body["image_url"].startswith("data:image/png;base64,")
                data = {"id": "model_1"}
            else:
                if "image" in request.url.path:
                    assert body["input"] == "file_xyz"
                data = {"code": 0, "data": {"task_id": "model_1"}}
        elif provider == "meshy":
            data = {"status": "SUCCEEDED", "consumed_credits": 10, "output": {"model_urls": {"glb": url}}}
        else:
            data = {"code": 0, "data": {"status": "success", "credits_consumed": 10, "output": {"model_url": url}}}
        return httpx.Response(200, json=data)

    with httpx.Client(transport=httpx.MockTransport(respond)) as client:
        def stream(method, url, **kwargs):
            kwargs.pop("trust_env")
            return client.stream(method, url, **kwargs)
        monkeypatch.setattr(httpx, "stream", stream)
        task = service.text("wooden stool")["task"]
        assert service.status(task)["credits"] == 10
        saved = service.import_asset(task)
        with pytest.raises(ValueError, match="already exists"):
            service.import_asset(task)
        inputs = project / "geometry" / "inputs"
        inputs.mkdir()
        (inputs / "photo.png").write_bytes(b"\x89PNG\r\n\x1a\nimage")
        service.image("photo.png")
        service.refine(task, "oak")
        assert calls[-1] == ("/openapi/v2/retexture" if provider == "meshy" else "/v3/models/texture")
    folder = project / "geometry/studio-model_1"
    assert (folder / "model.glb").read_bytes() == triangle()
    assert json.loads((folder / "provenance.json").read_text())["engineering_verification"] is False
    assert not (project / "build").exists()
    visible = json.dumps([saved, service.inspect(), service.jobs()])
    assert "fake-secret" not in visible and "signature" not in visible
    with pytest.raises(ValueError, match="allowance"):
        Generation(provider, project, name="studio", max_jobs=3, images=True).text("repeat")


def test_denied_operations_never_contact_a_service(project, monkeypatch):
    monkeypatch.setattr(httpx, "stream", lambda *_a, **_kw: pytest.fail("unexpected network call"))
    monkeypatch.setenv("ALBERTI_MESHY_KEY", "fake-secret")
    service = Generation("meshy", project, name="one", max_jobs=0, images=False)
    tools = {tool.name for tool in asyncio.run(server(service).list_tools())}
    assert tools == {"geometry_providers", "geometry_jobs", "geometry_status", "geometry_import"}
    with pytest.raises(ValueError, match="allowance"):
        service.text("stool")
    with pytest.raises(ValueError, match="disabled"):
        service.image("item.png")
    with pytest.raises(ValueError, match="Unknown task"):
        service.status("other_account")
    with pytest.raises(ValueError, match="outside"):
        service.http.download("https://assets.meshy.ai.example.org/file.glb")
    service.images = True
    with pytest.raises(ValueError, match="regular file"):
        service.image("../private.png")
    with pytest.raises(ValueError, match="HTTPS"):
        Generation("custom", project, endpoint="http://example.org", name="two", max_jobs=1, images=True)


def test_ambiguous_submit_consumes_allowance_and_never_exposes_response(project, monkeypatch):
    monkeypatch.setenv("ALBERTI_TRIPO_KEY", "fake-secret")
    service = Generation("tripo", project, name="studio", max_jobs=1, images=False)
    calls = []

    def fail(request):
        calls.append(request.url.path)
        return httpx.Response(503, content=b"fake-secret and private response")

    with httpx.Client(transport=httpx.MockTransport(fail)) as client:
        monkeypatch.setattr(httpx, "stream", lambda method, url, **kw: client.stream(method, url))
        with pytest.raises(ValueError, match="HTTP 503") as error:
            service.text("chair")
        assert "fake-secret" not in str(error.value)
        assert service.jobs()["submissions"][0]["task"] is None
        with pytest.raises(ValueError, match="allowance"):
            service.text("chair")
    assert calls == ["/v3/generation/text-to-model"]


def test_real_stdio_session_and_loopback_generation(project):
    requests = []

    class Local(BaseHTTPRequestHandler):
        def do_POST(self):
            if self.path == "/jobs/other/cancel":
                self.send_response(200)
                self.end_headers()
                self.wfile.write(b'{"status":"cancelled"}')
                return
            requests.append(json.loads(self.rfile.read(int(self.headers["content-length"]))))
            self.send_response(200)
            self.end_headers()
            self.wfile.write(b'{"id":"test123"}' if len(requests) == 1 else b'{"id":"other"}')

        def do_GET(self):
            self.send_response(200)
            self.end_headers()
            if self.path == "/jobs/test123":
                self.wfile.write(json.dumps({"status": "succeeded", "output": {"glb": origin + "/result"}}).encode())
            elif self.path == "/result":
                self.wfile.write(triangle())

    async def exercise():
        params = StdioServerParameters(command=sys.executable, env={"ALBERTI_HOME": str(project.parent / "home")},
            args=["-m", "tcad.cli", "geometry", "serve", "--provider", "custom", "--endpoint", origin,
                  "--project", str(project), "--max-jobs", "2"])
        async with stdio_client(params) as (reader, writer), ClientSession(reader, writer) as client:
            await client.initialize()
            names = {tool.name for tool in (await client.list_tools()).tools}
            assert "geometry_cancel" in names and "geometry_generate_from_image" not in names
            result = await client.call_tool("geometry_generate_from_text", {"prompt": "a stool"})
            assert not result.isError
            task = result.structuredContent["task"]
            imported = await client.call_tool("geometry_import", {"task": task})
            assert imported.structuredContent["status"] == "unverified"
            second = await client.call_tool("geometry_generate_from_text", {"prompt": "an armchair"})
            cancelled = await client.call_tool("geometry_cancel", {"task": second.structuredContent["task"]})
            assert cancelled.structuredContent["state"] == "cancelled"

    with ThreadingHTTPServer(("127.0.0.1", 0), Local) as http:
        origin = f"http://127.0.0.1:{http.server_port}"
        thread = threading.Thread(target=http.serve_forever)
        thread.start()
        try:
            asyncio.run(exercise())
        finally:
            http.shutdown()
            thread.join()
    assert requests == [{"operation": "text", "prompt": text} for text in ("a stool", "an armchair")]
    assert (project / "geometry/custom-test123/model.glb").read_bytes() == triangle()
