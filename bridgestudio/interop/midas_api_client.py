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


import sys as _sys
from pathlib import Path as _Path
_BS_ROOT = _Path(__file__).resolve().parents[2]
if str(_BS_ROOT) not in _sys.path:
    _sys.path.insert(0, str(_BS_ROOT))
del _sys, _Path, _BS_ROOT
import json
import os
from pathlib import Path

import requests

HERE = Path(__file__).resolve().parents[2]
CFG = HERE / "midas_api_config.json"


class MidasAPI:
    def __init__(self, cfg_path: str | Path | None = None, timeout: int = 60):
        path = Path(cfg_path) if cfg_path else CFG
        cfg = (json.loads(path.read_text(encoding="utf-8"))
               if path.is_file() else {})
        if cfg_path is not None:
            # 显式参数优先：测试和批处理可固定使用指定配置。
            base = cfg.get("base_url", "")
            key = cfg.get("mapi_key", "")
        else:
            # 默认推荐通过环境变量/系统凭据注入；本地 JSON 仅兼容旧用法。
            base = (os.getenv("BRIDGESTUDIO_MIDAS_BASE_URL")
                    or os.getenv("MIDAS_MAPI_BASE_URL")
                    or cfg.get("base_url", ""))
            key = (os.getenv("BRIDGESTUDIO_MIDAS_API_KEY")
                   or os.getenv("MIDAS_MAPI_KEY")
                   or cfg.get("mapi_key", ""))
        self.base = base.rstrip("/")
        self.key = key
        if not self.base or not self.key:
            raise RuntimeError(
                "Midas API 凭据未配置：设置 BRIDGESTUDIO_MIDAS_BASE_URL / "
                "BRIDGESTUDIO_MIDAS_API_KEY，或提供含 base_url / mapi_key 的配置文件")
        if not self.base.lower().startswith("https://"):
            raise RuntimeError("Midas API 含密钥请求只允许 https:// 端点")
        self.timeout = timeout
        self.session = requests.Session()
        self.session.headers.update({"MAPI-Key": self.key})
        # 始终校验服务器证书。企业环境需要自定义 CA 时，由 requests 的
        # REQUESTS_CA_BUNDLE / CURL_CA_BUNDLE 机制提供；不能为图省事把携带
        # API Key 的连接降级为 verify=False。
        ca_bundle = os.getenv("BRIDGESTUDIO_MIDAS_CA_BUNDLE") or None
        self.session.verify = ca_bundle if ca_bundle else True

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
