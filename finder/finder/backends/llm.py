"""Any vision LLM as a detector or as a final check.

Providers:
  openai     (default) any OpenAI-compatible /chat/completions server: LM Studio, Ollama,
             llama.cpp server, vLLM, OpenAI, OpenRouter, Gemini's OpenAI endpoint, ...
  anthropic  Anthropic's Messages API (Claude models)

Configuration (environment variables):
  FINDER_LLM_PROVIDER  openai | anthropic                 (default openai)
  FINDER_LLM_URL       base URL, e.g. http://localhost:1234/v1 (LM Studio),
                       http://localhost:11434/v1 (Ollama), https://api.openai.com/v1
                       (default http://localhost:1234/v1; anthropic: https://api.anthropic.com)
  FINDER_LLM_MODEL     model name (required for most servers; LM Studio uses the loaded model)
  FINDER_LLM_KEY       API key (falls back to OPENAI_API_KEY / ANTHROPIC_API_KEY)
"""
import base64
import json
import os
import re
import urllib.error
import urllib.request

import cv2

from ..types import Detection

TIMEOUT = 120


def _cfg():
    provider = os.environ.get("FINDER_LLM_PROVIDER", "openai").lower()
    if provider == "anthropic":
        url = os.environ.get("FINDER_LLM_URL", "https://api.anthropic.com").rstrip("/")
        key = os.environ.get("FINDER_LLM_KEY") or os.environ.get("ANTHROPIC_API_KEY", "")
        model = os.environ.get("FINDER_LLM_MODEL", "claude-sonnet-5-5")
    else:
        url = os.environ.get("FINDER_LLM_URL", "http://localhost:1234/v1").rstrip("/")
        key = os.environ.get("FINDER_LLM_KEY") or os.environ.get("OPENAI_API_KEY", "")
        model = os.environ.get("FINDER_LLM_MODEL", "")
    return provider, url, key, model


def available():
    provider, url, key, model = _cfg()
    if provider == "anthropic" and not key:
        return False, "set ANTHROPIC_API_KEY or FINDER_LLM_KEY"
    try:
        req = urllib.request.Request(url + ("/v1/models" if provider == "anthropic" else "/models"),
                                     headers=_headers(provider, key))
        with urllib.request.urlopen(req, timeout=5):
            pass
        return True, f"{provider} at {url}" + (f", model {model}" if model else "")
    except (OSError, urllib.error.URLError) as e:
        return False, f"{provider} server not reachable at {url} ({e})"


def _headers(provider, key):
    h = {"Content-Type": "application/json"}
    if provider == "anthropic":
        h.update({"x-api-key": key, "anthropic-version": "2023-06-01"})
    elif key:
        h["Authorization"] = f"Bearer {key}"
    return h


def _jpeg_b64(img, max_side=1024):
    h, w = img.shape[:2]
    s = min(1.0, max_side / max(h, w))
    if s < 1.0:
        img = cv2.resize(img, (int(w * s), int(h * s)), interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 88])
    return base64.b64encode(buf.tobytes()).decode("ascii")


def ask(prompt, images, max_tokens=400):
    """Sends text + images (BGR arrays) to the configured vision LLM; returns its text reply."""
    provider, url, key, model = _cfg()
    if provider == "anthropic":
        content = [{"type": "image", "source": {"type": "base64", "media_type": "image/jpeg",
                                                "data": _jpeg_b64(im)}} for im in images]
        content.append({"type": "text", "text": prompt})
        body = {"model": model, "max_tokens": max_tokens, "messages": [{"role": "user", "content": content}]}
        endpoint = url + "/v1/messages"
    else:
        content = [{"type": "text", "text": prompt}]
        content += [{"type": "image_url", "image_url": {"url": "data:image/jpeg;base64," + _jpeg_b64(im)}}
                    for im in images]
        body = {"messages": [{"role": "user", "content": content}], "max_tokens": max_tokens, "temperature": 0}
        if model:
            body["model"] = model
        endpoint = url + "/chat/completions"
    req = urllib.request.Request(endpoint, data=json.dumps(body).encode(), headers=_headers(provider, key))
    with urllib.request.urlopen(req, timeout=TIMEOUT) as r:
        reply = json.loads(r.read().decode("utf-8"))
    if provider == "anthropic":
        return "".join(b.get("text", "") for b in reply.get("content", []) if b.get("type") == "text")
    return reply["choices"][0]["message"]["content"]


def _json_from(text):
    m = re.search(r"\{.*\}", text, re.S)
    if not m:
        raise ValueError(f"no JSON in reply: {text[:200]!r}")
    return json.loads(m.group(0))


def _ref_note(references):
    return (" The first image(s) show what the object looks like (reference photos); the LAST image is the "
            "scene to search." if references else "")


def detect(image_bgr, target, references=None):
    refs = list(references or [])[:3]
    prompt = (f"Find the {target} in the scene image.{_ref_note(refs)} Reply with JSON only: "
              '{"found": true/false, "confidence": 0-1, "box": [x0, y0, x1, y1] as fractions of the '
              'scene width and height (0-1) or null, "reason": "short"}. Say found=false if you are not sure '
              "it is this exact object (similar-looking objects do not count).")
    data = _json_from(ask(prompt, refs + [image_bgr]))
    if not data.get("found") or not data.get("box"):
        return []
    h, w = image_bgr.shape[:2]
    x0, y0, x1, y1 = data["box"]
    if max(x0, y0, x1, y1) > 1.5:          # some models answer in pixels
        x0, x1, y0, y1 = x0 / w, x1 / w, y0 / h, y1 / h
    box = (int(x0 * w), int(y0 * h), int(x1 * w), int(y1 * h))
    return [Detection(box, float(data.get("confidence", 0.5)), "llm", target, data.get("reason", ""))]


def verify(crop_bgr, target, references=None):
    """Asks whether a crop shows the target. Returns (is_target: bool, confidence: float, reason)."""
    refs = list(references or [])[:3]
    prompt = (f"Does the last image show a {target}?{_ref_note(refs)} Reply with JSON only: "
              '{"match": true/false, "confidence": 0-1, "reason": "short"}. Similar-looking but different '
              "objects are not a match.")
    data = _json_from(ask(prompt, refs + [crop_bgr]))
    return bool(data.get("match")), float(data.get("confidence", 0.5)), str(data.get("reason", ""))
