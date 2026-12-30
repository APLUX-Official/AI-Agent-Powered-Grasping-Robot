#!/usr/bin/env bash
set -euo pipefail

source_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
claw="$HOME/.local/bin/openclaw"
state="$HOME/.local/share/iq8-qwen-openclaw/openclaw-state"
config="$state/openclaw.json"
plugin="$state/local-plugins/iq8-vision"
test -r "$HOME/openclaw-grap-jazzy/tools/request_grasp.py"

batch=$(mktemp)
trap 'rm -f -- "$batch"' EXIT
python3 - "$config" "$plugin" <<'PY' > "$batch"
import json
import sys
from pathlib import Path

config = json.loads(Path(sys.argv[1]).read_text())
plugin = Path(sys.argv[2]) / "index.mjs"
models = config["models"]["providers"]["geniex"]["models"]
model_index = next(i for i, model in enumerate(models)
                   if model["id"] == "qualcomm/Qwen3-4B-Instruct-2507")
paths = config.get("plugins", {}).get("load", {}).get("paths", [])
tools = config["tools"]
denied = [tool for tool in tools.get("deny", []) if tool != "*"]
changes = {
    "agents.defaults.skills": ["grasp-object"],
    f"models.providers.geniex.models[{model_index}].compat.supportsTools": True,
    "plugins.load.paths": list(dict.fromkeys([*paths, str(plugin)])),
    "plugins.entries.iq8-vision.enabled": True,
    "plugins.entries.iq8-vision.hooks.allowConversationAccess": True,
    "tools.allow": ["skills_read"],
    "tools.deny": denied,
    "tools.toolSearch.enabled": False,
}
json.dump([{"path": path, "value": value} for path, value in changes.items()], sys.stdout)
PY

install -D -m 644 "$source_dir/openclaw.plugin.json" "$plugin/openclaw.plugin.json"
install -D -m 644 "$source_dir/index.mjs" "$plugin/index.mjs"
"$claw" config set --batch-file "$batch" --dry-run
backup=$(mktemp "$config.before-iq8-vision.XXXXXX")
cp -- "$config" "$backup"
printf 'OpenClaw 配置备份 %s\n' "$backup"

workspace=$("$claw" config get agents.defaults.workspace)
install -D -m 644 "$source_dir/SKILL.md" "$workspace/skills/grasp-object/SKILL.md"
"$claw" config set --batch-file "$batch"
systemctl --user restart iq8-openclaw-gateway.service
"$claw" skills info grasp-object
