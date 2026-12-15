"""Standard Claude Code client for relays requiring it."""
import json
import os
import shutil
import subprocess
import tempfile

from local_keys import OPUS


def message(prompt):
    executable = shutil.which("claude")
    if not executable:
        raise RuntimeError("此中转站需要安装 Claude Code 并加入 PATH")
    env = os.environ.copy()
    env.pop("OPENAI_API_KEY", None)
    if env.get("ANTHROPIC_AUTH_TOKEN"):
        env["ANTHROPIC_API_KEY"] = env.pop("ANTHROPIC_AUTH_TOKEN")
    if not env.get("ANTHROPIC_API_KEY"):
        raise RuntimeError("Missing Claude credentials")
    args = [executable, "-p", "--bare", "--strict-mcp-config", "--tools", "",
            "--no-session-persistence", "--model", OPUS, "--output-format", "json"]
    with tempfile.TemporaryDirectory() as cwd:
        try:
            process = subprocess.run(args, cwd=cwd, env=env, input=prompt.encode("utf8"),
                                     capture_output=True, timeout=180)
        except subprocess.TimeoutExpired:
            raise RuntimeError("Claude Code 复核超时") from None
    if process.returncode:
        raise RuntimeError("Claude Code 请求失败，请检查中转站余额及模型权限")
    data = json.loads(process.stdout)
    if data.get("is_error") or OPUS not in data.get("modelUsage", {}):
        raise RuntimeError("Claude Code 未确认 Opus 5.5 响应")
    return data["result"].strip()
