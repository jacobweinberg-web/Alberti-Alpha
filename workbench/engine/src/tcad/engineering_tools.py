"""One data-only engineering tool contract for local agents and stdio MCP."""
import argparse
import asyncio
import hashlib
import json
import sys
from pathlib import Path
from typing import Literal

from pydantic import BaseModel, ConfigDict, Field, ValidationError


class Empty(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True)


class SchemaRequest(Empty):
    kind: Literal["design", "subsystem"]


class PartRequest(Empty):
    query: str = ""


class VisualRequest(Empty):
    view: str | None = None


class RockingOffsets(Empty):
    com_y_mm: tuple[float, float] = (0., 0.)
    negative_setback_mm: tuple[float, float] = (0., 0.)
    positive_setback_mm: tuple[float, float] = (0., 0.)
    height_mm: tuple[float, float] = (0., 0.)
    gyration_mm: tuple[float, float] = (0., 0.)
    angle_deg: tuple[float, float] = (0., 0.)


class RockingEdge(Empty):
    setback_mm: float = Field(default=0., ge=0, allow_inf_nan=False)
    inward_deformation_mm: float = Field(default=0., ge=0, allow_inf_nan=False)


class DynamicRockingEdge(Empty):
    stiffness_n_m: float = Field(gt=0, allow_inf_nan=False)
    damping_ns_m: float = Field(ge=0, allow_inf_nan=False)
    friction: float = Field(ge=0, allow_inf_nan=False)


class DynamicRockingRequest(Empty):
    negative_edge: DynamicRockingEdge
    positive_edge: DynamicRockingEdge
    duration_s: float = Field(default=1., gt=0, le=5)
    sample_hz: int = Field(default=240, ge=1, le=1000)
    friction_speed_m_s: float = Field(default=.001, gt=0, allow_inf_nan=False)
    max_step_s: float = Field(default=.001, gt=0, allow_inf_nan=False)


class RockingRequest(Empty):
    angle_deg: float = Field(gt=-90, lt=90)
    static_friction: float = Field(ge=0, allow_inf_nan=False)
    offsets: RockingOffsets = Field(default_factory=RockingOffsets)
    negative_edge: RockingEdge | None = None
    positive_edge: RockingEdge | None = None
    uniform_compression_mm: float = Field(default=0., ge=0, allow_inf_nan=False)
    dynamic: DynamicRockingRequest | None = None


TOOLS = {
    "tcad_visual": ("Read the blind inspection packet. Pass a listed view filename to see that CAD image.", "design"),
    "tcad_parts": ("Search the parts library by ID or terms such as linear bearing, Raspberry Pi or M4 bolt. Returns dimensions and limitations where available.", None),
    "tcad_design_schema": ("Get the JSON schema for design.yaml or subsystem.yaml.", None),
    "tcad_inspect": ("Read the bound design, objectives and saved build without executing design code. "
                     "Check last_build.verdict, failures, unchecked, open, retention and next_actions. "
                     "A null verdict means no matching report. Inspection never verifies a design.", "design"),
    "tcad_cantilever": ("Calculate bending, yielding and unloaded modes of a rectangular beam.", None),
    "tcad_solid": ("Solve a supplied tetrahedral mesh for static stress, reactions and displacement.", None),
    "tcad_step_solid": ("Mesh the bound STEP part and solve a static face-load study.", "step"),
    "tcad_calibrate": ("Fit linear actuator ratings and compare with held-out traces. Use declared units.", None),
    "tcad_contact_calibrate": ("Fit one contact interface from compression, sliding, paired or breakaway trials. Reserve whole trials for checking force errors.", None),
    "tcad_rocking": ("Predict planar rocking and sensitivity to declared tolerances. Requires --trusted-build to execute the bound design's Python.", "design"),
}
STUDIES = {"tcad_cantilever": "cantilever", "tcad_solid": "solid", "tcad_step_solid": "step-solid"}


def describe(name):
    if name not in TOOLS:
        raise ValueError("Unknown tool. Run tcad tools list")
    if name in STUDIES:
        from tcad.structural_study import schema
        inputs = schema(STUDIES[name])
    elif name == "tcad_visual":
        inputs = VisualRequest.model_json_schema()
    elif name == "tcad_rocking":
        inputs = RockingRequest.model_json_schema()
    elif name == "tcad_parts":
        inputs = PartRequest.model_json_schema()
    elif name == "tcad_calibrate":
        from alberti_physics.calibration import Measurements
        inputs = Measurements.model_json_schema()
    elif name == "tcad_contact_calibrate":
        from alberti_physics.contact_calibration import Measurements
        inputs = Measurements.model_json_schema()
    else:
        inputs = (SchemaRequest if name == "tcad_design_schema" else Empty).model_json_schema()
    description, binding = TOOLS[name]
    return dict(name=name, description=description, binding=binding, inputSchema=inputs)


def _summary(result):
    if "section_response" in result:
        return {k: v for k, v in result.items() if k != "elastic_mesh"} | {
            "bending_hz": result["elastic_mesh"]["bending_hz"]}
    import math
    omit = {"mesh_study", "element_stresses_mpa", "support_reactions_n", "displacements_mm", "von_mises_mpa"}
    summary = {k: v for k, v in result.items() if k not in omit}
    displacement = result["displacements_mm"]
    peak = max(range(len(displacement)), key=lambda i: math.hypot(*displacement[i]))
    return {**summary, "node_count": len(displacement), "element_count": len(result["von_mises_mpa"]),
            "max_displacement_mm": math.hypot(*displacement[peak]), "max_displacement_node": peak,
            "net_reaction_n": [math.fsum(axis) for axis in zip(*result["support_reactions_n"], strict=True)]}


def _execute(name, args, design, step):
    if name == "tcad_rocking":
        import math
        from dataclasses import asdict
        from alberti_physics.edges import edge_variation
        from alberti_physics.support import from_design
        from tcad.schema import SchemaError

        request = RockingRequest.model_validate_json(encode(args))
        angle = math.radians(request.angle_deg)
        if angle == 0:
            raise ValueError("Expected a nonzero release angle")
        try:
            support, source = from_design(design)
        except SchemaError as exc:
            raise ValueError(str(exc)) from exc
        prediction = support.swing(angle, static_friction=request.static_friction)
        variation = edge_variation(
            support, angle,
            negative_edge=request.negative_edge.model_dump() if request.negative_edge is not None else None,
            positive_edge=request.positive_edge.model_dump() if request.positive_edge is not None else None,
            uniform_compression_mm=request.uniform_compression_mm, **request.offsets.model_dump())
        result = dict(source=source, support=asdict(support), angle_deg=request.angle_deg,
                      static_friction=request.static_friction, prediction=prediction,
                      conditional_sticking_variation=variation, engineering_verification=False)
        if request.dynamic is not None:
            from alberti_physics.dynamic_rocking import Edge, simulate

            settings = request.dynamic.model_dump()
            for side in ("negative_edge", "positive_edge"):
                settings[side] = Edge(**settings[side])
            result["dynamic"] = simulate(support, angle, **settings)
        return result
    if name == "tcad_visual":
        from tcad.visual_review import inspect_packet
        return inspect_packet(design, VisualRequest.model_validate(args).view)
    if name == "tcad_parts":
        from tcad.hardware_catalog import search_parts
        return {"parts": list(search_parts(PartRequest.model_validate(args).query)),
                "usage": "Query an exact shaft ID for nominal mates and placement guidance. "
                         "Use tcad add <design> <id> for a separate component. Review limitations before relying on a fit. "
                         "Use fasten on a bolted connection for checked hardware. Add nut: true and washers: true as needed. "
                         "Never install the same hardware twice. "
                         "Dimensions are simplified. Threads, strength and supplier availability are unchecked."}
    if name == "tcad_design_schema":
        from tcad.design_tools import design_schema
        return {"json_schema": design_schema(SchemaRequest.model_validate(args).kind)}
    if name == "tcad_inspect":
        from tcad.design_tools import inspect_design
        Empty.model_validate(args)
        return inspect_design(design)
    if name == "tcad_contact_calibrate":
        from alberti_physics.contact_calibration import Measurements, fit
        return fit(Measurements.model_validate(args))
    if name == "tcad_calibrate":
        from alberti_physics.calibration import Measurements, fit, MAX_INPUT_BYTES
        if len(json.dumps(args, ensure_ascii=False).encode()) > MAX_INPUT_BYTES:
            raise ValueError("Calibration exceeds input limit")
        spec = Measurements.model_validate(args)
        return {"synthetic": spec.source.synthetic, "source": spec.source.model_dump(),
                "actuator": spec.actuator.model_dump(), **fit(spec)}
    from tcad.structural_study import solve
    if args.get("schema") != "tcad." + STUDIES[name] + "/1":
        raise ValueError("Study schema does not match selected tool")
    return _summary(solve(args, step if name == "tcad_step_solid" else None))


def encode(value):
    return json.dumps(value, sort_keys=True, allow_nan=False, separators=(",", ":"))


def failure(name, error):
    if isinstance(error, ValidationError):
        errors = [{"field": list(e["loc"]), "message": e["msg"]} for e in error.errors()[:20]]
    else:
        errors = [{"message": str(error)[:1000]}]
    return {"schema": "tcad.tool/1", "tool": name, "status": "error", "errors": errors,
            "engineering_verification": False}


def call(name, args, design=None, step=None, *, trusted_build=False):
    try:
        if name not in TOOLS or not isinstance(args, dict):
            raise ValueError("Expected a known tool and JSON object")
        if name == "tcad_rocking" and not trusted_build:
            raise ValueError("Rocking rebuilds design Python. Start with --trusted-build for a trusted design.")
        binding = TOOLS[name][1]
        if binding and {"step": step, "design": design}[binding] is None:
            raise ValueError(f"Missing --{binding} binding")
        raw = encode(args).encode()
        if len(raw) > 8 * 1024**2:
            raise ValueError("Input exceeds 8 MiB")
        result = _execute(name, args, design, step)
        encode(result)
        return {"schema": "tcad.tool/1", "tool": name, "status": "completed",
                "arguments_sha256": hashlib.sha256(raw).hexdigest(),
                "engineering_verification": False, "result": result}
    except (ValueError, ArithmeticError, OSError, RecursionError) as error:
        return failure(name, error)


async def serve(design, step, trusted_build=False):
    from mcp import types
    from mcp.server.lowlevel import Server
    from mcp.server.stdio import stdio_server

    server = Server("tcad")
    names = [name for name, (_, binding) in TOOLS.items()
             if (binding is None or {"design": design, "step": step}[binding] is not None)
             and (name != "tcad_rocking" or trusted_build)]

    # On Windows native CAD/math imports can block while a worker is reading stdin.
    from tcad import design_tools  # noqa: F401
    entries = [types.Tool(name=name, description=TOOLS[name][0], inputSchema=describe(name)["inputSchema"])
               for name in names]

    @server.list_tools()
    async def catalog():
        return entries

    @server.call_tool(validate_input=False)
    async def invoke(name, arguments):
        response = await asyncio.to_thread(call, name, arguments, design, step, trusted_build=trusted_build)
        if name == "tcad_visual" and "png_base64" in response.get("result", {}):
            png = response["result"].pop("png_base64")
            return types.CallToolResult(content=[types.ImageContent(type="image", data=png, mimeType="image/png")],
                                        structuredContent=response)
        return types.CallToolResult(content=[types.TextContent(type="text", text=encode(response))],
                                    structuredContent=response, isError=response["status"] == "error")

    async with stdio_server() as (reader, writer):
        await server.run(reader, writer, server.create_initialization_options())


def main(argv):
    parser = argparse.ArgumentParser(prog="tcad tools")
    commands = parser.add_subparsers(dest="action", required=True)
    commands.add_parser("list")
    commands.add_parser("describe").add_argument("name")
    invoke = commands.add_parser("call")
    invoke.add_argument("name")
    invoke.add_argument("--input", help="JSON file or - for stdin. Defaults to an empty object")
    for command in [invoke, commands.add_parser("serve")]:
        command.add_argument("--design", type=Path)
        command.add_argument("--step", type=Path)
        command.add_argument("--trusted-build", action="store_true", help="Allow rocking analysis to rebuild trusted design code")
    args = parser.parse_args(argv)
    try:
        if args.action == "serve":
            asyncio.run(serve(args.design, args.step, args.trusted_build))
            return 0
        if args.action == "list":
            response = {"schema": "tcad.catalog/1", "tools": [
                dict(name=name, description=description, binding=binding)
                for name, (description, binding) in TOOLS.items()]}
        elif args.action == "describe":
            response = describe(args.name)
        else:
            data = {}
            if args.input:
                from tcad.structural_study import _unique
                limit = 8 * 1024**2
                if args.input == "-":
                    raw = sys.stdin.buffer.read(limit + 1)
                else:
                    with Path(args.input).open("rb") as stream:
                        raw = stream.read(limit + 1)
                if len(raw) > limit:
                    raise ValueError("Input exceeds 8 MiB")
                data = json.loads(raw.decode("utf-8-sig"), object_pairs_hook=_unique)
            response = call(args.name, data, args.design, args.step, trusted_build=args.trusted_build)
    except (ValueError, OSError, RecursionError, ImportError) as error:
        if args.action == "serve":
            print(f"Cannot start TCAD MCP. Install the agent extra. {error}", file=sys.stderr)
            return 2
        response = failure(args.name, error)
    print(encode(response))
    return 2 if response.get("status") == "error" else 0
