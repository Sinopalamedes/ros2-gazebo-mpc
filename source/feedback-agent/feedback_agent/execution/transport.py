"""Bounded loopback client for the existing P1 /health and /tool API.

No automatic retries: a timeout does not prove that motion was rejected.
"""
import json
import math
from urllib.error import HTTPError, URLError
from urllib.parse import urlsplit
from urllib.request import Request, build_opener, ProxyHandler, HTTPRedirectHandler
from .protocol import ExecutionError


class NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        return None


class HttpTransport:
    def __init__(self, base_url, timeout_s=2.0):
        parsed = urlsplit(base_url)
        if (parsed.scheme != "http" or parsed.hostname not in ("127.0.0.1", "localhost", "::1")
                or parsed.username or parsed.password or parsed.path not in ("", "/")
                or parsed.query or parsed.fragment):
            raise ValueError("LOOPBACK_URL_REQUIRED")
        if type(timeout_s) not in (int, float) or not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("INVALID_TIMEOUT")
        self.base_url = base_url.rstrip("/")
        self.timeout_s = timeout_s
        self.opener = build_opener(ProxyHandler({}), NoRedirect())

    def _request(self, path, payload=None):
        data = None if payload is None else json.dumps(payload, allow_nan=False).encode("utf-8")
        if data is not None and len(data) > 262144:
            raise ExecutionError("REQUEST_TOO_LARGE")
        request = Request(self.base_url + path, data=data, headers={"Content-Type": "application/json"})
        try:
            with self.opener.open(request, timeout=self.timeout_s) as response:
                raw = response.read(262145)
                if len(raw) > 262144:
                    raise ExecutionError("INVALID_RESPONSE")
                result = json.loads(raw)
        except HTTPError as error:
            # Never surface raw server text into model prompts/logs.
            error.close()
            raise ExecutionError("P1_REQUEST_REJECTED") from None
        except (URLError, TimeoutError, OSError):
            raise ExecutionError("P1_UNAVAILABLE") from None
        except (ValueError, UnicodeError):
            raise ExecutionError("INVALID_RESPONSE") from None
        if not isinstance(result, dict):
            raise ExecutionError("INVALID_RESPONSE")
        return result

    def health(self):
        return self._request("/health")

    def __call__(self, tool, arguments):
        result = self._request("/tool", {"method": tool, "arguments": arguments})
        if not isinstance(result.get("result"), dict):
            raise ExecutionError("INVALID_RESPONSE")
        return result["result"]
