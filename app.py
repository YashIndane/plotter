"""Web front end for the pen plotter.  Run:  uvicorn app:app --host 0.0.0.0 --port 8000"""
import asyncio, io, json, os, re, signal, sys, uuid
from collections import deque
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Literal, Optional

from fastapi import Depends, FastAPI, File, Form, Header, HTTPException, UploadFile
from fastapi.responses import FileResponse
from PIL import Image
from pydantic import BaseModel, Field, ValidationError

BASE = Path(__file__).resolve().parent
JOBS = BASE / "jobs"
JOBS.mkdir(exist_ok=True)
GENERATOR = BASE / "image_to_gcode_modes.py"
PLOTTER = BASE / "plot_gcodes.py"
# override if the libraries live in different Python installations
GEN_PY = os.getenv("GEN_PYTHON", sys.executable)
PLOT_PY = os.getenv("PLOTTER_PYTHON", sys.executable)

state = {"state": "idle", "job": None, "progress": None, "result": None}
log = deque(maxlen=15)
proc = None          # running plot/frame process
signals_sent = 0     # never more than 2, a third could interrupt cleanup
watcher = None


class Settings(BaseModel):
    mode: Literal["lines", "outline", "edges", "hatch", "portrait"] = "lines"
    width: float = Field(297, ge=20, le=380)
    height: float = Field(280, ge=20, le=330)
    offset_x: float = Field(0, ge=0, le=360)
    offset_y: float = Field(0, ge=0, le=310)
    margin: float = Field(10, ge=0, le=50)
    resolution: float = Field(4, ge=2, le=8)
    threshold: Optional[int] = Field(None, ge=0, le=255)
    invert: bool = False
    canny_low: int = Field(50, ge=1, le=254)
    canny_high: int = Field(140, ge=2, le=255)
    hatch_spacing: float = Field(1.5, ge=0.5, le=5)
    simplify: float = Field(0.2, ge=0, le=1)
    join: float = Field(0.5, ge=0, le=3)
    min_length: float = Field(1, ge=0, le=10)
    feed: float = Field(30, ge=5, le=80)


def from_page(x_plotter: str = Header(None)):
    """Other web sites cannot send this header, so they cannot move the machine."""
    if x_plotter != "1":
        raise HTTPException(403, "Request did not come from the plotter page.")


def job_file(job: str, name: str) -> Path:
    if not re.fullmatch(r"[0-9a-f]{12}", job) or not (JOBS / job / name).is_file():
        raise HTTPException(404, "That drawing was not found.")
    return JOBS / job / name


def send_stop(now: bool):
    global signals_sent
    if proc and proc.returncode is None and signals_sent < (2 if now else 1):
        proc.send_signal(signal.SIGINT)
        signals_sent += 1
        return True
    return False


async def stop_process(now: bool):
    if send_stop(now):
        state["state"] = "stopping"
    if now and signals_sent == 1:
        await asyncio.sleep(0.3)
        send_stop(True)


@asynccontextmanager
async def lifespan(_):
    yield
    if proc and proc.returncode is None:      # server shutting down
        await stop_process(True)
        await proc.wait()


app = FastAPI(lifespan=lifespan)


@app.get("/")
def index():
    return FileResponse(BASE / "index.html")


@app.get("/style.css")
def style():
    return FileResponse(BASE / "style.css")


@app.post("/generate", dependencies=[Depends(from_page)])
async def generate(file: UploadFile = File(...), settings: str = Form(...)):
    try:
        s = Settings(**json.loads(settings))
    except (ValueError, ValidationError) as err:
        raise HTTPException(400, f"Invalid settings: {err}")
    if s.offset_x + s.width > 380 or s.offset_y + s.height > 330:
        raise HTTPException(400, "Offset plus size goes outside the 380 x 330 mm bed.")
    if state["state"] != "idle":
        raise HTTPException(409, f"The plotter is busy {state['state']}. Try again later.")
    state["state"] = "generating"
    try:
        data = await file.read(15_000_001)
        if len(data) > 15_000_000:
            raise HTTPException(400, "Image is larger than 15 MB.")
        try:
            img = Image.open(io.BytesIO(data))
            kind, pixels = img.format, img.width * img.height
        except Exception:
            raise HTTPException(400, "That file is not a readable image.")
        if kind not in ("PNG", "JPEG") or pixels > 25_000_000:
            raise HTTPException(400, "Use a PNG or JPEG of 25 megapixels or less.")

        job = uuid.uuid4().hex[:12]
        folder = JOBS / job
        folder.mkdir()
        source = folder / ("input.png" if kind == "PNG" else "input.jpg")
        source.write_bytes(data)
        cmd = [GEN_PY, str(GENERATOR), str(source), "-o", str(folder / "drawing.gcode")]
        for key, value in s.model_dump().items():
            flag = "--" + key.replace("_", "-")
            if key == "invert":
                cmd += [flag] if value else []
            elif value is not None:
                cmd += [flag, str(value)]
        child = await asyncio.create_subprocess_exec(
            *cmd, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT)
        try:
            out, _ = await asyncio.wait_for(child.communicate(), 1800)
        except asyncio.TimeoutError:
            child.kill()
            await child.wait()
            raise HTTPException(500, "Generation took over 30 minutes. Lower the resolution.")
        text = out.decode(errors="replace").strip()
        if child.returncode:
            hint = ("Out of memory. Lower the resolution." if child.returncode == -9
                    else "\n".join(text.splitlines()[-4:]))
            raise HTTPException(400, hint)
        summary = text.splitlines()[-1]
        (folder / "meta.json").write_text(json.dumps({"summary": summary, "mode": s.mode}))
        return {"job": job}
    finally:
        state["state"] = "idle"


@app.get("/preview/{job}")
def preview_page(job: str):
    job_file(job, "drawing.gcode")
    return FileResponse(BASE / "preview.html")


@app.get("/jobs/{job}/meta")
def meta(job: str):
    return json.loads(job_file(job, "meta.json").read_text())


@app.get("/jobs/{job}/preview.png")
def preview_image(job: str):
    return FileResponse(job_file(job, "drawing_preview.png"))


@app.get("/jobs/{job}/drawing.gcode")
def download(job: str):
    return FileResponse(job_file(job, "drawing.gcode"), filename=f"{job}.gcode")


async def watch(child):
    text = ""
    while chunk := await child.stdout.read(256):
        text += chunk.decode(errors="replace")
        found = re.findall(r"Stroke (\d+)/(\d+)", text)
        if found:
            state["progress"] = [int(n) for n in found[-1]]
        *lines, text = re.split(r"[\r\n]", text)
        log.extend(l for l in lines if l and not l.startswith("Stroke "))
    if text and not text.startswith("Stroke "):
        log.append(text)
    code = await child.wait()
    state["result"] = "stopped" if signals_sent else "failed" if code else "done"
    state["state"] = "idle"


@app.post("/jobs/{job}/{action}", dependencies=[Depends(from_page)])
async def start(job: str, action: Literal["frame", "plot"]):
    global proc, signals_sent, watcher
    gcode = job_file(job, "drawing.gcode")
    if state["state"] != "idle":
        raise HTTPException(409, f"The plotter is busy {state['state']}.")
    state.update(state="framing" if action == "frame" else "plotting",
                 job=job, progress=None, result=None)
    log.clear()
    signals_sent = 0
    cmd = [PLOT_PY, "-u", str(PLOTTER), str(gcode)] + (["--frame"] if action == "frame" else [])
    try:
        proc = await asyncio.create_subprocess_exec(
            *cmd, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT,
            start_new_session=True)
    except OSError as err:
        state["state"] = "idle"
        raise HTTPException(500, f"Could not start the plotter script: {err}")
    watcher = asyncio.create_task(watch(proc))
    return {"ok": True}


@app.post("/stop", dependencies=[Depends(from_page)])
async def stop(now: bool = False):
    await stop_process(now)
    return {"ok": True}


@app.get("/status")
def status():
    return {**state, "log": list(log)}
