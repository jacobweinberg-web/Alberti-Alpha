# Connect a 3D generation provider

Use your own Meshy or Tripo API account, or a local service implementing the
job protocol below. The chat model and the geometry provider are independent.
Alberti loads each account through the existing MCP server settings.

## Connect an account

On the machine running your agent, open `workbench/engine` and run
`uv sync --extra geometry`. This installs the optional bridge in the checkout's
virtual environment. The command below checks the configuration without making
a request. Replace the project path with an existing directory.

```sh
uv run --extra geometry tcad geometry inspect --provider meshy --project "/absolute/path/to/project"
```

1. In **Settings → Tools → All projects → MCP servers**, choose **Add server**
   and **Command**. Use a distinct name such as `meshy-studio`.
2. Set **Command** to the absolute path to `workbench/engine/.venv/Scripts/tcad.exe`
   on Windows or `workbench/engine/.venv/bin/tcad` on macOS and Linux.
3. Enter one argument per line, with no surrounding quotes even for paths with spaces.
   This example authorizes one submission. Use zero to inspect first.

```text
geometry
serve
--provider
meshy
--name
studio
--project
C:\Projects\DeskLamp
--max-jobs
1
```

4. Under **Environment variables**, add the variable for the chosen provider.
   Check **Secret** and enter the API key there. Keep it out of chat, command
   arguments, design files and version control.
5. Save and open a fresh agent session. Ask which geometry tools and allowances
   are available. Add another server with a different name to use another account.

| Provider argument | Sensitive variable             | Generation API                                                                      |
| ----------------- | ------------------------------ | ----------------------------------------------------------------------------------- |
| `meshy`           | `ALBERTI_MESHY_KEY`            | [Meshy v2](https://docs.meshy.ai/en/api/v2/text-to-3d)                              |
| `tripo`           | `ALBERTI_TRIPO_KEY`            | [Tripo v3](https://developers.tripo3d.ai/en/docs/generation-text-to-model/standard) |
| `custom`          | `ALBERTI_CUSTOM_KEY` if needed | Add `--endpoint` and an origin such as `http://127.0.0.1:8080`                      |

**Access and spending.** The server is available to MCP-capable agents in the
environment. The project argument selects where files go. It does not restrict
which threads can call the tools. Only enable generation in an environment you
trust. The server sends requests directly to the chosen service. Provider credits,
data retention and licensing terms apply.

`--max-jobs` defaults to zero. A positive value sets a cumulative attempt limit
for this project, provider origin and account name. Increase that number to
authorize more work, or set it to `unlimited`. A refinement counts as another
attempt. This controls submissions, not currency or provider charges. A timeout
can still mean the provider accepted a job. Check the provider dashboard before
retrying. The host keeps a local ledger in `~/.alberti/geometry.sqlite` or the
directory selected by `ALBERTI_HOME`. A different name creates a separate ledger
scope. This is a convenience control for trusted agents, not a billing boundary.

Image uploads are off by default. Add `--allow-images` only if you want agents
to send files from `geometry/inputs` in the configured project. Only place
approved PNG and JPEG files there. The bridge sends the original bytes,
including metadata, with a 20 MB limit. Remove that flag to stop uploads,
set the allowance to zero to stop new jobs, or disable or remove the server
to disconnect. Existing imports stay in the project.

## Use it in chat

Try “Use my Meshy account to generate one untextured desk lamp shade. Check
its status and import the GLB when ready. Do not submit a second job.”

The agent can inspect `geometry_providers`, list recent `geometry_jobs`, call
`geometry_generate_from_text` or `geometry_generate_from_image`, and use the
returned task ID with `geometry_status` and `geometry_import`.
`geometry_refine` starts a separate texture task. Remote cancellation is exposed
only for the custom protocol. Disconnecting does not cancel a cloud job.

Each import creates `geometry/<account>-<task>/model.glb` and `provenance.json`.
The importer checks the container and requires embedded mesh data. It does not
establish scale, material properties, safety, printability or fit. The mesh
remains a reference file, separate from the CAD model pane and verification.
No existing asset is overwritten. The transfer limit is 256 MiB.

## Connect a local generator or another API

The custom origin must use HTTPS, except for loopback HTTP. The bridge sends
JSON and an optional bearer token. Implement these routes in the service or an
adapter. The origin and credentials come from server settings only.

| Request                                                                               | Response                                                                                           |
| ------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------- |
| `POST /jobs` with `{"operation":"text","prompt":"desk lamp"}`                         | `{"id":"lamp_1"}`                                                                                  |
| `POST /jobs` with `{"operation":"image","mime":"image/png","image_base64":"..."}`     | A new ID                                                                                           |
| `POST /jobs` with `{"operation":"refine","source":"lamp_1","prompt":"brushed steel"}` | A new ID                                                                                           |
| `GET /jobs/lamp_1`                                                                    | `{"status":"succeeded","progress":100,"output":{"glb":"http://127.0.0.1:8080/models/lamp_1.glb"}}` |
| `POST /jobs/lamp_1/cancel`                                                            | `{"status":"cancelled"}`                                                                           |

Use letters, digits, underscores and hyphens for IDs. States are `queued`,
`running`, `succeeded`, `failed`, `cancelled` and `expired`. Progress is an optional
integer percentage and `credits` an optional number. Serve the GLB at the same
origin using an absolute URL, optionally signed. Downloads omit API credentials
and reject redirects. The bridge never saves signed download URLs in its ledger.
