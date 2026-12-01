"""FastAPI back end for the ARC3D desktop app. Contract: docs/API.md.

Binds to 127.0.0.1 only. Every /api route except /api/health needs the
per-launch token in X-Arc3d-Token, so other local software or web pages
can't drive the converter.
"""

from __future__ import annotations

import hmac
import json
from pathlib import Path
from typing import Any, Protocol

from fastapi import Body, FastAPI, Request
from fastapi.concurrency import run_in_threadpool
from fastapi.responses import FileResponse, HTMLResponse, JSONResponse, Response
from fastapi.staticfiles import StaticFiles
from starlette.middleware.trustedhost import TrustedHostMiddleware

from .. import __version__, packs, progress, robots, slicer
from ..diagnostics import ConversionError
from ..export import ExportBlocked, Mode, convert_text
from .buffers import BufferStore
from .session import Session, SessionError, resource_root

TOKEN_HEADER = "X-Arc3d-Token"


class Desktop(Protocol):
    """Native services only the desktop shell can provide."""

    def dialog(self, kind: str, start_dir: str | None) -> str | None: ...

    def reveal(self, path: Path) -> None: ...


def _diag_list(diags) -> list[dict]:
    return [d.to_dict() for d in diags]


def _asset_cache(entry: dict | None) -> dict[str, str]:
    """Library meshes never change during a run; an imported pack's can be replaced under the
    same id, so the browser must revalidate those."""
    return {"Cache-Control": "no-cache" if entry and entry.get("custom") else "max-age=86400"}


def create_app(session: Session, token: str, desktop: Desktop | None = None, static_dir: Path | None = None) -> FastAPI:
    app = FastAPI(title="ARC3D", version=__version__, docs_url=None, redoc_url=None, openapi_url=None)
    app.add_middleware(TrustedHostMiddleware, allowed_hosts=["127.0.0.1", "localhost", "testserver"])
    buffers = BufferStore()
    app.state.buffers = buffers
    app.state.session = session

    def _view_response(view: dict[str, Any]) -> Response:
        """The session view as JSON, its large parts (moves, robot samples, KRL and G-code text,
        trace) as descriptors of buffers the front end fetches from /api/buffers when it does not
        hold them (buffers.py). Written once: returning the dict would let FastAPI walk it first
        (jsonable_encoder). The view is plain JSON types already; anything else (or a NaN) is an
        error here, not a silent conversion."""
        packed = buffers.pack_view(view)
        return Response(json.dumps(packed, allow_nan=False, separators=(",", ":")), media_type="application/json")

    @app.middleware("http")
    async def require_token(request: Request, call_next):
        path = request.url.path
        if path.startswith("/api/") and path != "/api/health":
            sent = request.headers.get(TOKEN_HEADER, "")
            if not hmac.compare_digest(sent.encode(), token.encode()):
                return JSONResponse({"detail": "missing or wrong token"}, status_code=401)
        # Requests that change or (re)build the session are a job GET /api/progress can follow.
        if path.startswith("/api/") and (request.method != "GET" or path == "/api/session"):
            with progress.job():
                return await call_next(request)
        return await call_next(request)

    @app.exception_handler(SessionError)
    async def session_error(_: Request, exc: SessionError):
        body: dict[str, Any] = {"detail": exc.detail}
        if exc.diagnostics:
            body["status"] = "errors"
            body["diagnostics"] = _diag_list(exc.diagnostics)
        body.update(exc.extra)
        return JSONResponse(body, status_code=exc.status)

    def _need(body: dict, key: str) -> Any:
        if not isinstance(body, dict) or not body.get(key):
            raise SessionError(422, f"'{key}' is required")
        return body[key]

    @app.get("/api/health")
    def health():
        return {"app": "arc3d-krl", "version": __version__, "desktop": desktop is not None}

    @app.get("/api/session")
    def get_session():
        return _view_response(session.view())

    @app.get("/api/buffers/{digest}")
    def get_buffer(digest: str):
        """The bytes a view's descriptor names by their SHA-256. The server keeps those of the
        last two views it sent. 404: the view that named it has been replaced, ask for the session.
        no-store: the app keeps the buffers of its current view in memory, and a new launch is a
        new port (a new origin), so a browser disk cache would only ever be written (G-code and KRL
        text included), never read."""
        data = buffers.get(digest)
        if data is None:
            return JSONResponse({"detail": "no such buffer: the view that named it has been replaced"}, status_code=404)
        return Response(data, media_type="application/octet-stream",
                        headers={"Cache-Control": "no-store"})

    @app.get("/api/progress")
    def get_progress():
        """What the running job is doing (never waits for it): {active: false} when idle."""
        return progress.snapshot()

    # Example programs shipped with the app (examples/, bundled into the exe): the start
    # screen's samples, so they always match the shipped mock config.
    examples_dir = resource_root() / "examples"
    example_titles = {
        "round_tube": "Round tube",
        "square_tube": "Square tube",
        "cone": "Cone",
        "cone_point": "Pointed cone",
        "two_layer_arcs": "Two layers with arcs",
        "errors": "File with errors",
    }

    @app.get("/api/prefs")
    def prefs_get():
        return {"prefs": session.ui_prefs()}

    @app.put("/api/prefs")
    def prefs_put(body: dict = Body(...)):
        return {"prefs": session.set_ui_prefs(_need(body, "prefs"))}

    @app.get("/api/examples")
    def example_list():
        return {
            "examples": [
                {"name": f"{stem}.gcode", "title": title}
                for stem, title in example_titles.items()
                if (examples_dir / f"{stem}.gcode").is_file()
            ]
        }

    @app.get("/api/examples/{name}")
    def example_text(name: str):
        stem = name.removesuffix(".gcode")
        path = examples_dir / f"{stem}.gcode"
        if stem not in example_titles or not path.is_file():  # only the listed files, no paths
            raise SessionError(404, f"no example {name!r}")
        return {"name": f"{stem}.gcode", "text": path.read_text(encoding="utf-8")}

    @app.get("/api/robots")
    def robot_list():
        return {"source": robots.catalog()["source"], "robots": robots.summaries()}

    @app.get("/api/robots/{robot_id}")
    def robot_entry(robot_id: str):
        e = robots.full_entry(robot_id)
        if e is None:
            raise SessionError(404, f"no robot {robot_id!r} in the library")
        return e

    # Robot meshes are public data (KUKA's Apache-2.0 descriptions): no token, so three.js
    # can load them by URL. Only plain file names of known models are served.
    @app.get(robots.ASSET_ROUTE + "/{robot_id}/{name:path}", include_in_schema=False)
    def robot_asset(robot_id: str, name: str):
        path = robots.asset_path(robot_id, name)
        if path is None:
            return JSONResponse({"detail": "not found"}, status_code=404)
        media = "model/gltf-binary" if path.suffix == ".glb" else None
        return FileResponse(path, media_type=media, headers=_asset_cache(robots.entry(robot_id)))

    # Torch meshes (cell CAD, tools/import_cell_cad.py): same rules as the robot meshes.
    @app.get(robots.TORCH_ASSET_ROUTE + "/{torch_id}/{name:path}", include_in_schema=False)
    def torch_asset(torch_id: str, name: str):
        path = robots.torch_asset_path(torch_id, name)
        if path is None:
            return JSONResponse({"detail": "not found"}, status_code=404)
        return FileResponse(path, media_type="model/gltf-binary", headers=_asset_cache(robots.torch_entry(torch_id)))

    # Display meshes of imported cell packs: same rules.
    @app.get(robots.CELL_ASSET_ROUTE + "/{cell_id}/{name:path}", include_in_schema=False)
    def cell_asset(cell_id: str, name: str):
        path = robots.cell_asset_path(cell_id, name)
        if path is None:
            return JSONResponse({"detail": "not found"}, status_code=404)
        return FileResponse(path, media_type="model/gltf-binary", headers=_asset_cache(robots.cell_entry(cell_id)))

    @app.get("/api/torches")
    def torch_list():
        return {"torches": robots.torch_list()}

    # --- packs (docs/PACKS.md) -------------------------------------------------------
    @app.get("/api/packs")
    def pack_list():
        return session.packs_view()

    @app.post("/api/packs/import")
    async def pack_import(request: Request):
        """JSON {path, replace?} (desktop: the path from dialog "open_pack"), or the raw .soopack
        bytes as application/octet-stream with ?name=<file name>&replace=true (browser)."""
        if request.headers.get("content-type", "").split(";")[0].strip() == "application/json":
            try:
                body = await request.json()
            except ValueError:
                raise SessionError(422, "body is not valid JSON") from None
            p = Path(_need(body, "path"))
            replace = body.get("replace") is True
            if not p.is_file():
                raise SessionError(404, f"pack file not found: {p}")
            if p.stat().st_size > packs.MAX_PACK_BYTES:
                raise SessionError(422, "pack rejected", extra={"status": "invalid", "reasons": [
                    f"the pack is {p.stat().st_size / 1e6:.1f} MB; the limit is {packs.MAX_PACK_BYTES / 1e6:.0f} MB"]})
            data, name = p.read_bytes(), p.name
            session.remember(last_pack_dir=str(p.parent))
        else:
            declared = request.headers.get("content-length")
            if declared and declared.isdigit() and int(declared) > packs.MAX_PACK_BYTES:
                raise SessionError(413, f"the pack is larger than {packs.MAX_PACK_BYTES / 1e6:.0f} MB")
            chunks, size = [], 0
            async for chunk in request.stream():
                size += len(chunk)
                if size > packs.MAX_PACK_BYTES:
                    raise SessionError(413, f"the pack is larger than {packs.MAX_PACK_BYTES / 1e6:.0f} MB")
                chunks.append(chunk)
            data = b"".join(chunks)
            if not data:
                raise SessionError(422, "no pack: send JSON {path} or the .soopack bytes")
            name = request.query_params.get("name")
            replace = request.query_params.get("replace") in ("1", "true")
        return session.import_pack(data, name, replace)

    @app.delete("/api/packs/{kind}/{pack_id}")
    def pack_remove(kind: str, pack_id: str):
        session.remove_pack(kind, pack_id)
        return {}

    @app.post("/api/cell/apply-pack")
    def cell_apply_pack(body: dict = Body(...)):
        session.apply_cell_pack(str(_need(body, "id")))
        return _view_response(session.view())

    @app.post("/api/config/open")
    def config_open(body: dict = Body(...)):
        session.open_config(_need(body, "path"))
        return _view_response(session.view())

    @app.put("/api/config/sections/{name}")
    def config_section(name: str, body: dict = Body(...)):
        session.update_section(name, body)
        return _view_response(session.view())

    @app.put("/api/config/settings")
    def config_settings(body: dict = Body(...)):
        session.update_settings(body)
        return _view_response(session.view())

    @app.post("/api/config/save")
    def config_save(body: dict = Body(default={})):
        session.save_config((body or {}).get("path"))
        return _view_response(session.view())

    @app.get("/api/config/toml")
    def config_toml():
        return {"text": session.cfg.raw_text}

    @app.post("/api/program/open")
    def program_open(body: dict = Body(...)):
        session.open_program(_need(body, "path"))
        return _view_response(session.view())

    @app.post("/api/program/text")
    def program_text(body: dict = Body(...)):
        text = body.get("text") if isinstance(body, dict) else None
        if not isinstance(text, str):
            raise SessionError(422, "'text' is required")
        session.set_program(str(body.get("name") or "untitled.gcode"), text)
        return _view_response(session.view())

    @app.post("/api/program/analyse")
    def program_analyse():
        """The session with the program fully analysed (robot planning and check included): what
        the app asks for after importing a part with analyse=later. If the program or config is
        replaced meanwhile, this stops and answers with the pending view of what replaced it."""
        return _view_response(session.view())

    def _analyse_now(value: Any) -> bool:
        if value in (None, "now"):
            return True
        if value == "later":
            return False
        raise SessionError(422, "analyse must be 'now' or 'later'")

    # --- parts from CAD: STEP / STL sliced into G-code (slicer.py) ------------------------
    @app.post("/api/model/import")
    async def model_import(request: Request):
        """JSON {path, mode, analyse} (desktop: a path from the "open_gcode" dialog), or the raw model
        bytes as application/octet-stream with ?name=<file name>&mode=add|replace&analyse=now|later
        (drag and drop). mode "add" puts the part on the plate next to the others; "replace" starts
        a new plate. analyse "later" answers once the part is sliced, with the program's pending
        view (no robot planning yet): the app asks about the orientation first, then sends
        POST /api/program/analyse."""
        if request.headers.get("content-type", "").split(";")[0].strip() == "application/json":
            try:
                body = await request.json()
            except ValueError:
                raise SessionError(422, "body is not valid JSON") from None
            if not isinstance(body, dict):
                raise SessionError(422, "body must be a JSON object")
            now = _analyse_now(body.get("analyse"))
            await run_in_threadpool(session.open_model, str(_need(body, "path")), str(body.get("mode") or "replace"))
            return _view_response(await run_in_threadpool(session.view, now))
        now = _analyse_now(request.query_params.get("analyse"))
        limit = slicer.MAX_MODEL_BYTES
        declared = request.headers.get("content-length")
        if declared and declared.isdigit() and int(declared) > limit:
            raise SessionError(413, f"the model is larger than {limit / 1e6:.0f} MB")
        chunks, size = [], 0
        async for chunk in request.stream():
            size += len(chunk)
            if size > limit:
                raise SessionError(413, f"the model is larger than {limit / 1e6:.0f} MB")
            chunks.append(chunk)
        data = b"".join(chunks)
        if not data:
            raise SessionError(422, "no model: send JSON {path} or the file's bytes")
        name = request.query_params.get("name") or "part.step"
        mode = request.query_params.get("mode") or "replace"
        await run_in_threadpool(session.import_model, name, data, mode)
        return _view_response(await run_in_threadpool(session.view, now))

    @app.put("/api/plate/settings")
    def plate_settings(body: dict = Body(...)):
        session.update_slice_settings(body)
        return _view_response(session.view())

    @app.put("/api/plate/parts/{part_id}")
    def plate_part(part_id: str, body: dict = Body(...)):
        session.update_part(part_id, body)
        return _view_response(session.view())

    @app.post("/api/plate/parts/{part_id}/suggest-orientation")
    async def plate_part_suggest(part_id: str):
        return await run_in_threadpool(session.suggest_orientation, part_id)

    @app.delete("/api/plate/parts/{part_id}")
    def plate_part_remove(part_id: str):
        session.remove_part(part_id)
        return _view_response(session.view())

    @app.post("/api/export")
    def export(body: dict = Body(...)):
        try:
            mode = Mode(body.get("mode", "mock"))
        except ValueError:
            raise SessionError(422, "mode must be 'mock' or 'production'")
        out_dir = Path(_need(body, "out_dir"))
        with session.lock:
            if session.program is None:
                raise SessionError(422, "no G-code loaded")
            try:
                result = convert_text(
                    session.program.text,
                    session.program.name,
                    session.cfg,
                    out_dir,
                    mode=mode,
                    name=body.get("name") or None,
                    slicer=session.slicer_record(),
                )
            except ExportBlocked as exc:
                return JSONResponse(
                    {"status": "blocked", "detail": "production export blocked", "reasons": exc.reasons},
                    status_code=409,
                )
            except ConversionError as exc:
                return JSONResponse(
                    {"status": "errors", "detail": f"{exc.stage}: conversion failed", "diagnostics": _diag_list(exc.diagnostics)},
                    status_code=422,
                )
            except ValueError as exc:  # e.g. invalid KRL module name
                raise SessionError(422, str(exc)) from exc
            except OSError as exc:
                raise SessionError(422, f"could not write output: {exc}") from exc
        session.remember(last_out_dir=str(out_dir))
        return {
            "status": "written",
            "out_dir": str(result.out_dir),
            "files": [str(p) for p in result.files.values()],
            "report": result.report,
        }

    @app.post("/api/dialog")
    def dialog(body: dict = Body(...)):
        if desktop is None:
            raise SessionError(501, "file dialogs are only available in the desktop app")
        kind = body.get("kind")
        starts = {
            "open_gcode": session.settings.get("last_gcode_dir") or session.settings.get("last_model_dir"),
            "open_config": str(session.config_path.parent) if session.config_path else None,
            "save_config": str(session.config_path.parent) if session.config_path else None,
            "choose_folder": session.settings.get("last_out_dir"),
            "open_pack": session.settings.get("last_pack_dir"),
        }
        if kind not in starts:
            raise SessionError(422, f"unknown dialog kind {kind!r}")
        try:
            return {"path": desktop.dialog(kind, starts[kind])}
        except Exception as exc:  # a native dialog failure must read as a reason, not "Internal Server Error"
            raise SessionError(500, f"the file dialog could not open: {exc}") from exc

    @app.post("/api/reveal")
    def reveal(body: dict = Body(...)):
        if desktop is None:
            raise SessionError(501, "showing files is only available in the desktop app")
        p = Path(_need(body, "path"))
        if not p.exists():
            raise SessionError(404, f"not found: {p}")
        desktop.reveal(p)
        return {}

    if static_dir and (static_dir / "index.html").is_file():
        index = static_dir / "index.html"
        app.mount("/assets", StaticFiles(directory=static_dir / "assets", check_dir=False), name="assets")

        @app.get("/{full_path:path}", include_in_schema=False)
        def spa(full_path: str):
            if full_path.startswith("api/"):
                return JSONResponse({"detail": "not found"}, status_code=404)
            candidate = (static_dir / full_path).resolve()
            if full_path and candidate.is_file() and static_dir.resolve() in candidate.parents:
                return FileResponse(candidate)
            return FileResponse(index)
    else:

        @app.get("/", include_in_schema=False)
        def no_frontend():
            return HTMLResponse(
                "<h1>ARC3D back end is running</h1><p>The front end is not built. "
                "Run <code>npm run build</code> in <code>frontend/</code>.</p>"
            )

    return app
