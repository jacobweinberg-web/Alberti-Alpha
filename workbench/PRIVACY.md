# Data in the Alberti source alpha

The [source launch command](../README.md#try-it-from-source) uses `~/.alberti` for the
server profile and skips importing an existing profile. The browser also keeps local state.
Designs, generated files, version history and inspection images may remain in your project
directory. Removing the profile leaves those files in place.

## What can leave the computer

- The documented development launch defaults product telemetry to off. Check environment
  overrides such as `T3CODE_TELEMETRY_ENABLED` and any configured diagnostics exporters.
  Local operation still uses network services, including dependency downloads and an
  upstream model catalog refresh.
- The AI provider you choose can receive prompts, project content, images and tool output.
  An agent with shell access can read files and run commands under its account. Check its
  access, the selected model and your provider's data terms before using private designs.
- A configured vision reviewer or geometry service may receive design content. The
  [stdio MCP server](README.md#stdio-mcp) passes results to its client, which may in
  turn share them with an AI provider.
- Building and exporting execute the project's Python code. Only run trusted sources.
  A local development server and a separate profile do not sandbox design code.

## Sharing a problem

Keep the pairing URL private. Use a small reproducible design you have permission to
publish. Review logs, screenshots, reports, model files and local paths before sharing.
A public issue is visible to everyone. Never post credentials, personal data, private
designs or security vulnerabilities in public issues.
