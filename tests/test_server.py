"""The warm HTTP service: files returned for a part, and its errors."""
import base64
import json
import threading
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer

import pytest
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer

from featrec import server


@pytest.fixture(scope="module")
def url():
    server.Handler.workers = server.Workers(1, timeout=120)
    httpd = ThreadingHTTPServer(("127.0.0.1", 0), server.Handler)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    yield f"http://127.0.0.1:{httpd.server_port}"
    httpd.shutdown()


def post(url, query, body):
    request = urllib.request.Request(f"{url}/process?{query}", data=body, method="POST")
    try:
        with urllib.request.urlopen(request, timeout=120) as response:
            return response.status, json.loads(response.read())
    except urllib.error.HTTPError as exc:
        return exc.code, json.loads(exc.read())


def test_returns_the_sdk_files(url, tmp_path):
    writer = STEPControl_Writer()
    writer.Transfer(BRepPrimAPI_MakeBox(30, 20, 10).Shape(), STEPControl_AsIs)
    writer.Write(str(tmp_path / "block.stp"))

    status, body = post(url, "name=block&ext=stp", (tmp_path / "block.stp").read_bytes())
    assert status == 200
    files = body["files"]
    assert sorted(f for f in files if not f.endswith(".glb")) == ["block.json", "block.png"]
    assert sum(f.endswith(".glb") for f in files) == 3  # plain, colored, dfm
    doc = json.loads(base64.b64decode(files["block.json"]))
    assert len(doc["parts"][0]["bodies"][0]["features"]["freeFlat"]) == 6


def test_rejects_bad_requests(url):
    assert post(url, "name=../x", b"x")[0] == 400
    assert post(url, "name=a&ext=iges", b"x")[0] == 400
    status, body = post(url, "name=junk", b"not a step file")
    assert status == 422 and "input.stp" not in body["error"]  # no temp paths leak
