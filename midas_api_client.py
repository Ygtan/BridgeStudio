# -*- coding: utf-8 -*-
"""MIDAS CIVIL NX 2026 云端 API 客户端（薄封装）。

配置从 midas_api_config.json 读取（含 MAPI-Key，禁止入库）。
端点命名遵循 Midas MAPI 约定：/db/NODE /db/ELEM /db/MATL /db/SECT
/db/STLD 等，/doc/new /doc/anal /post/table 等。

用法::
    from midas_api_client import MidasAPI
    api = MidasAPI()
    api.doc_new()
    api.put("NODE", {"Assign": {"1": {"X": 0, "Y": 0, "Z": 0}}})
    nodes = api.get("NODE")
"""
from __future__ import annotations

import json
from pathlib import Path

import requests
import urllib3

urllib3.disable_warnings()

HERE = Path(__file__).resolve().parent
CFG = HERE / "midas_api_config.json"


class MidasAPI:
    def __init__(self, cfg_path: str | Path | None = None, timeout: int = 60):
        cfg = json.loads(Path(cfg_path or CFG).read_text(encoding="utf-8"))
        self.base = cfg["base_url"].rstrip("/")
        self.key = cfg["mapi_key"]
        self.timeout = timeout
        self.session = requests.Session()
        self.session.headers.update({"MAPI-Key": self.key})
        self.session.verify = False

    def _req(self, method: str, path: str, body=None, timeout=None):
        url = self.base + path
        kwargs = {"timeout": timeout or self.timeout}
        if body is not None:
            kwargs["json"] = body
        r = self.session.request(method, url, **kwargs)
        try:
            data = r.json()
        except Exception:
            data = {"text": r.text}
        if r.status_code >= 400:
            return {"ok": False, "status": r.status_code, "data": data}
        return {"ok": True, "status": r.status_code, "data": data}

    # ---- doc ----
    def doc_new(self):
        return self._req("POST", "/doc/new", {})

    def doc_open(self, path: str):
        return self._req("POST", "/doc/open", {"Argument": path})

    def doc_close(self):
        return self._req("POST", "/doc/close", {})

    def doc_anal(self):
        return self._req("POST", "/doc/anal", {})

    # ---- db ----
    def get(self, name: str, key: str | None = None):
        path = f"/db/{name}" + (f"/{key}" if key is not None else "")
        return self._req("GET", path)

    def put(self, name: str, body: dict):
        return self._req("POST", f"/db/{name}", body)

    def update(self, name: str, body: dict):
        return self._req("PUT", f"/db/{name}", body)

    def delete(self, name: str, key: str | None = None):
        path = f"/db/{name}" + (f"/{key}" if key is not None else "")
        return self._req("DELETE", path)

    # ---- post ----
    def table(self, body: dict):
        return self._req("POST", "/post/table", body)


if __name__ == "__main__":
    api = MidasAPI()
    print("BASE:", api.base)
    print("NODE:", api.get("NODE"))
