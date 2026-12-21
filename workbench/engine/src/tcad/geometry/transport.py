"""One provider origin per connection. Signed asset requests carry no API credentials."""

import json

import httpx


class Transport:
    def __init__(self, origin: str, key: str | None, *, asset_domain: str | None = None):
        try:
            url = httpx.URL(origin)
        except httpx.InvalidURL:
            raise ValueError("Invalid generation endpoint") from None
        local = url.host in ("127.0.0.1", "::1", "localhost")
        if (not url.host or url.userinfo or url.query or url.fragment or url.path != "/"
                or not (url.scheme == "https" or local and url.scheme == "http")):
            raise ValueError("Use an HTTPS origin or a loopback HTTP origin without credentials or a path")
        self.origin = str(url).rstrip("/")
        self.key = key
        self.asset_domain = asset_domain

    def _fetch(self, method: str, url: str, limit: int, **kwargs) -> bytes:
        # Do not follow redirects or inherit proxy credentials. Never echo a signed URL or response body.
        try:
            with httpx.stream(method, url, timeout=60, follow_redirects=False, trust_env=False, **kwargs) as response:
                if not response.is_success:
                    raise ValueError(f"Generation service returned HTTP {response.status_code}")
                data = bytearray()
                for chunk in response.iter_bytes(65536):
                    if len(data) + len(chunk) > limit:
                        raise ValueError("Generation response exceeds the size limit")
                    data.extend(chunk)
                return bytes(data)
        except (httpx.HTTPError, httpx.InvalidURL, UnicodeError):
            raise ValueError("Generation service connection failed. Check job status before resubmitting.") from None

    def request(self, method: str, path: str, *, payload=None, upload=None) -> dict:
        headers = {"Authorization": f"Bearer {self.key}"} if self.key else {}
        if upload:
            mime, data = upload
            files = {"file": ("input.png" if mime == "image/png" else "input.jpg", data, mime)}
        else:
            files = None
        raw = self._fetch(method, self.origin + path, 2_000_000, headers=headers, json=payload, files=files)
        try:
            body = json.loads(raw)
        except (ValueError, RecursionError):
            raise ValueError("Generation service returned invalid JSON") from None
        if not isinstance(body, dict):
            raise ValueError("Expected a generation task object")
        return body

    def download(self, url: str) -> bytes:
        try:
            asset = httpx.URL(url)
        except httpx.InvalidURL:
            raise ValueError("Invalid asset address") from None
        same_origin = asset.copy_with(path="/", query=None, fragment=None) == httpx.URL(self.origin + "/")
        vendor = (self.asset_domain and asset.scheme == "https" and asset.port is None
                  and asset.host.endswith("." + self.asset_domain))
        if asset.userinfo or asset.fragment or not (same_origin or vendor):
            raise ValueError("Refusing an asset outside the provider's download origins")
        return self._fetch("GET", str(asset), 256 * 1024**2)
