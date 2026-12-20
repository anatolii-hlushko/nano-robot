"""Checks the vision-LLM backend against a local stand-in OpenAI-compatible server.

It verifies the request shape (text + base64 images in chat/completions), JSON reply parsing,
box conversion, and the verify path. No real model is needed.

  .venv/Scripts/python tests/test_llm_backend.py
"""
import json
import os
import sys
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

seen = {}


class FakeLLM(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def do_GET(self):  # /models
        self._send({"data": [{"id": "fake-vision"}]})

    def do_POST(self):
        body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
        content = body["messages"][0]["content"]
        seen["images"] = sum(1 for c in content if c["type"] == "image_url")
        seen["auth"] = self.headers.get("Authorization")
        prompt = content[0]["text"]
        answer = ('{"match": true, "confidence": 0.9, "reason": "green cap, moustache"}' if "Does the last image" in prompt
                  else 'Sure! {"found": true, "confidence": 0.8, "box": [0.4, 0.5, 0.78, 1.0], "reason": "figure"}')
        self._send({"choices": [{"message": {"content": answer}}]})

    def _send(self, obj):
        data = json.dumps(obj).encode()
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)


def main():
    srv = HTTPServer(("127.0.0.1", 0), FakeLLM)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    os.environ.update({"FINDER_LLM_PROVIDER": "openai", "FINDER_LLM_URL": f"http://127.0.0.1:{srv.server_port}/v1",
                       "FINDER_LLM_MODEL": "fake-vision", "FINDER_LLM_KEY": "test-key"})
    from finder import sources
    from finder.backends import llm
    from finder.core import Finder

    ok, why = llm.available()
    assert ok, why
    img = sources.load(os.path.join(HERE, "samples", "luigi_near.jpg"))
    ref = sources.load(os.path.join(HERE, "samples", "luigi_reference.jpg"))
    dets = llm.detect(img, "Luigi figurine", [ref])
    assert seen["images"] == 2, seen            # reference + scene
    assert seen["auth"] == "Bearer test-key", seen
    assert dets and dets[0].box == (320, 300, 624, 600), dets
    res = Finder(["llm"]).find(img, "Luigi figurine", [ref], verify=True)
    assert res.found and res.llm_verdict.startswith("match"), res
    print("llm backend OK:", dets[0].box, "|", res.llm_verdict)
    srv.shutdown()


if __name__ == "__main__":
    main()
