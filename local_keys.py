"""Local credentials only. Never run helpers from imported settings."""
import ctypes as c
import getpass
import json
import os
from pathlib import Path
from urllib.parse import urlsplit

OPUS = "claude-opus-5-5"


def keyfile():
    return Path(os.environ["LOCALAPPDATA"]) / "Real2SimViewer" / "openai.dpapi"


def crypt(data, encrypt):
    class Blob(c.Structure):
        _fields_ = [("length", c.c_uint32), ("data", c.c_void_p)]

    buf = c.create_string_buffer(data)
    source = Blob(len(data), c.addressof(buf))
    result = Blob()
    lib = c.windll.crypt32
    fn = lib.CryptProtectData if encrypt else lib.CryptUnprotectData
    if not fn(c.byref(source), None, None, None, None, 1, c.byref(result)):
        raise c.WinError()
    try:
        return c.string_at(result.data, result.length)
    finally:
        c.windll.kernel32.LocalFree(c.c_void_p(result.data))


def save(value):
    if not value.startswith("sk-") or not value.isascii() or any(x.isspace() for x in value):
        raise ValueError("Invalid key format")
    target = keyfile()
    target.parent.mkdir(exist_ok=True, parents=True)
    tmp = target.with_suffix(".tmp")
    tmp.write_bytes(crypt(value.encode(), True))
    tmp.replace(target)


def configure():
    if os.name == "nt" and not os.getenv("OPENAI_API_KEY") and keyfile().is_file():
        try:
            os.environ["OPENAI_API_KEY"] = crypt(keyfile().read_bytes(), False).decode()
        except (OSError, ValueError):
            print("Could not open local key. Run local_keys.py to replace it.")
    os.environ["ANTHROPIC_MODEL"] = OPUS
    if any(os.getenv(k) for k in ("ANTHROPIC_AUTH_TOKEN", "ANTHROPIC_API_KEY", "ANTHROPIC_BASE_URL")):
        return
    path = Path.home() / ".claude" / "settings.json"
    try:
        settings = json.loads(path.read_text(encoding="utf-8-sig"))["env"]
        base = settings.get("ANTHROPIC_BASE_URL") or "https://api.anthropic.com"
        endpoint(base)
        for name in ("ANTHROPIC_AUTH_TOKEN", "ANTHROPIC_API_KEY"):
            value = settings.get(name)
            if isinstance(value, str) and value.strip():
                os.environ["ANTHROPIC_BASE_URL"] = base
                os.environ[name] = value.strip()
                break
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        print("Claude settings unavailable. Optional review may be unavailable.")


def endpoint(base):
    u = urlsplit(base)
    if u.scheme != "https" or not u.hostname or u.username or u.password or u.query or u.fragment:
        raise ValueError("Invalid Claude HTTPS endpoint")
    root = base.rstrip("/")
    return root + ("/messages" if root.endswith("/v1") else "/v1/messages")


if __name__ == "__main__":
    save(getpass.getpass("OpenAI key (hidden): ").strip())
    print("Saved for current Windows user.")
