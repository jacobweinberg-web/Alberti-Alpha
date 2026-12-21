"""Optional geometry-provider bridge for Alberti's existing stdio MCP settings."""

import argparse
import json
import logging
import sys
from pathlib import Path


def server(service):
    from mcp.server.fastmcp import FastMCP

    app = FastMCP(f"geometry-{service.name}", log_level="WARNING")
    app.add_tool(service.inspect, name="geometry_providers",
                 description="Inspect this 3D provider, project, supported operations and submission allowance.")
    app.add_tool(service.jobs, name="geometry_jobs",
                 description="List the last 50 submissions. A missing task ID means the outcome is unknown.")
    app.add_tool(service.status, name="geometry_status")
    app.add_tool(service.import_asset, name="geometry_import")
    if service.max_jobs != 0:
        app.add_tool(service.text, name="geometry_generate_from_text")
        if service.images:
            app.add_tool(service.image, name="geometry_generate_from_image")
        if "refine" in service.driver.capabilities:
            app.add_tool(service.refine, name="geometry_refine")
    if "cancel" in service.driver.capabilities:
        app.add_tool(service.cancel, name="geometry_cancel")
    return app


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(prog="tcad geometry")
    parser.add_argument("action", choices=["serve", "inspect"], help="run a stdio MCP server or print its configuration")
    parser.add_argument("--provider", required=True, choices=["meshy", "tripo", "custom"])
    parser.add_argument("--project", type=Path, required=True, help="absolute project directory")
    parser.add_argument("--name", help="account identifier (defaults to provider name)")
    parser.add_argument("--endpoint", help="custom provider origin only")
    parser.add_argument("--max-jobs", default="0", help="total submission attempts for this account and project, or unlimited")
    parser.add_argument("--allow-images", action="store_true", help="enable uploads from the project's geometry/inputs")
    args = parser.parse_args(argv)
    try:
        from .service import Generation
        import mcp.server.fastmcp
    except ImportError:
        parser.error("install the geometry extra, e.g. uv run --extra geometry tcad geometry ...")
    try:
        limit = None if args.max_jobs == "unlimited" else int(args.max_jobs)
        if limit is not None and limit < 0:
            raise ValueError("Expected a nonnegative job allowance")
        service = Generation(args.provider, args.project, name=args.name or args.provider, max_jobs=limit,
                             images=args.allow_images, endpoint=args.endpoint)
        if args.action == "inspect":
            print(json.dumps(service.inspect(), indent=2))
        else:
            # HTTP client request logs can contain signed result URLs.
            logging.getLogger("httpx").setLevel(logging.WARNING)
            server(service).run(transport="stdio")
    except (ValueError, OSError) as error:
        print(json.dumps({"error": str(error)}), file=sys.stderr)
        return 2
    return 0
