# finder — find any object with a camera, for any LLM

`finder` locates an object in a photo or a live camera frame from a **text description**,
optionally helped by **reference photos** of the exact object and **colour hints**. It runs on a
PC or server (CPU or GPU), not on the robot. The NanoTank's ESP32 only streams video.

Any LLM can use it:
- **Any MCP client** (Claude Code / Claude Desktop, LM Studio, Cursor, VS Code, ...) calls it as
  tools through the included MCP server.
- **Any vision LLM** can be one of its detectors or the final judge, through an
  OpenAI-compatible API (LM Studio, Ollama, llama.cpp, vLLM, OpenAI, OpenRouter, Gemini) or
  Anthropic's API.

## How it decides

```
image ──► detectors ─────────────────────────────► candidates ──► re-score ──► best ──► (optional) LLM check
          yolo: YOLO-World, text + general category              reference photos: colour similarity
          reference: feature match to reference photos            colour hints: penalty if missing
          llm: vision LLM searches the image (if no local one)   colour-only boxes never count alone
```

Open-vocabulary detectors know **categories** much better than **names**. YOLO-World doesn't know
"Luigi", but it reliably sees a figurine as a "person". So `finder` searches the target text
together with a general category, picked automatically for figures, cars, plush toys and balls.
It then decides *which* object it is from the reference photos, colour hints or the vision LLM.
For look-alikes, such as Luigi and Mario, give a reference photo or use `verify`.

## Setup

```powershell
cd finder
python -m venv .venv
.venv\Scripts\python -m pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu
.venv\Scripts\python -m pip install -r requirements.txt
```

On a machine with an NVIDIA GPU, install the CUDA build of PyTorch instead (see pytorch.org).
`finder` then uses the GPU automatically, and can run a bigger model:
`FINDER_YOLO_MODEL=yolov8x-worldv2.pt`. The first run downloads the YOLO-World weights
(~25 MB) and its CLIP text encoder (~340 MB).

Check what's available:

```powershell
.venv\Scripts\python -m finder.cli --status
```

## Command line

```powershell
.venv\Scripts\python -m finder.cli photo.jpg "Luigi figurine" --ref tests\samples\luigi_reference.jpg --colors green,blue --out found.jpg
.venv\Scripts\python -m finder.cli mjpeg:http://192.168.4.1:81/raw "Luigi figurine" --verify
```

It prints JSON: `found`, the `best` box with confidence and notes, every detection, and
`best_horizontal_position` (-1 left edge … 0 centre … +1 right edge), which a robot can steer by.
The exit code is 0 when found.

## MCP server (any MCP client)

Tools: `find_object` (file or URL), `find_in_camera` (fresh MJPEG frame, default the NanoTank),
`finder_status`. Each result is JSON text, for any model, plus the annotated image, for models
with vision.

Claude Code:
```powershell
claude mcp add finder -- C:\Projects\nano-robot\finder\.venv\Scripts\python.exe C:\Projects\nano-robot\finder\run_mcp.py
```
`run_mcp.py` works from any working directory.

Claude Desktop / LM Studio / Cursor (`mcp.json` style):
```json
{
  "mcpServers": {
    "finder": {
      "command": "C:\\Projects\\nano-robot\\finder\\.venv\\Scripts\\python.exe",
      "args": ["C:\\Projects\\nano-robot\\finder\\run_mcp.py"],
      "env": {
        "FINDER_CAMERA_URL": "http://192.168.4.1:81/raw",
        "FINDER_LLM_URL": "http://localhost:1234/v1"
      }
    }
  }
}
```

## Vision LLM backend (optional)

| Variable | Meaning | Default |
|---|---|---|
| `FINDER_LLM_PROVIDER` | `openai` (any OpenAI-compatible server) or `anthropic` | `openai` |
| `FINDER_LLM_URL` | base URL | `http://localhost:1234/v1` (LM Studio); anthropic: `https://api.anthropic.com` |
| `FINDER_LLM_MODEL` | model name | LM Studio: the loaded model; anthropic: `claude-sonnet-5-5` |
| `FINDER_LLM_KEY` | API key (falls back to `OPENAI_API_KEY` / `ANTHROPIC_API_KEY`) | — |

Examples: Ollama `FINDER_LLM_URL=http://localhost:11434/v1 FINDER_LLM_MODEL=llava`;
OpenAI `FINDER_LLM_URL=https://api.openai.com/v1 FINDER_LLM_MODEL=<a vision model>`;
Claude `FINDER_LLM_PROVIDER=anthropic`.

The LLM is used in two ways. With `verify`, it confirms the best candidate (recommended before
reporting a find). With `--backends llm`, or when no local detector is installed, it searches the
whole image itself.

## Other settings

| Variable | Meaning |
|---|---|
| `FINDER_YOLO_MODEL` | YOLO-World weights, e.g. `yolov8m-worldv2.pt`, `yolov8x-worldv2.pt` |
| `FINDER_DEVICE` | force `cpu`, `cuda`, `cuda:1`, `mps` |
| `FINDER_CAMERA_URL` | default camera for `find_in_camera` |

## Tests

```powershell
.venv\Scripts\python tests\test_finder.py        # Luigi photos must be found, maze photos must not
.venv\Scripts\python tests\test_llm_backend.py   # LLM backend against a stand-in OpenAI-compatible server
```

Current result on the NanoTank maze photos: 10/10 (3 Luigi photos found with the box on him, 7
maze photos without him correctly empty). About 0.2 s per 800×600 frame on a laptop CPU after
the model loads (first call ~8 s).

## Limits

- Text alone finds the *kind* of object. Telling apart similar toys needs reference photos or
  `verify`.
- Colour hints are deliberately weak, because cheap cameras wash colours out.
- The reference backend's feature matching works best on textured or printed objects. Plain
  plastic toys rely on the colour-similarity score instead.
