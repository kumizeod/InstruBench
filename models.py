"""Only the local process handles credentials. No model output is executable."""

import base64, json, os, getpass, sys, urllib.request, urllib.error
from functools import lru_cache


class NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        return None


@lru_cache(None)
def secret(name):
    value = os.environ.get(name)
    if not value and sys.stdin.isatty() and not os.environ.get("LAB_NO_PROMPT"):
        value = getpass.getpass(name + " (hidden, Enter to skip): ")
    if not value:
        raise RuntimeError("Missing " + name)
    return value.strip()


def post(url, headers, payload):
    req = urllib.request.Request(
        url,
        json.dumps(payload, allow_nan=False).encode(),
        {"Content-Type": "application/json", **headers},
    )
    try:
        with urllib.request.build_opener(NoRedirect).open(req, timeout=240) as res:
            return json.load(res)
    except urllib.error.HTTPError as e:
        if e.code == 429 and url.startswith("https://api.openai.com/"):
            body = e.read(8192).lower()
            if b"no credits remaining" in body or b"insufficient_quota" in body:
                raise RuntimeError("OpenAI API 余额不足，请充值或更换密钥") from None
        raise RuntimeError(
            f"API HTTP {e.code}. Check credential, model access and quota."
        ) from None
    except OSError:
        raise RuntimeError("API connection failed") from None


def gpt(prompt, images, schema):
    content = [dict(type="input_text", text=prompt)]
    for p in images:
        mime = "png" if p.suffix == ".png" else "jpeg"
        content.append(
            dict(
                type="input_image",
                image_url="data:image/"
                + mime
                + ";base64,"
                + base64.b64encode(p.read_bytes()).decode(),
            )
        )
    payload = dict(
        model="gpt-6.3-astra",
        store=False,
        input=[dict(role="user", content=content)],
        text=dict(
            format=dict(type="json_schema", name="result", strict=True, schema=schema)
        ),
    )
    r = post(
        "https://api.openai.com/v1/responses",
        {"Authorization": "Bearer " + secret("OPENAI_API_KEY")},
        payload,
    )
    if r.get("status") != "completed":
        raise RuntimeError("Incomplete GPT response")
    return json.loads(
        "".join(
            t["text"]
            for part in r["output"]
            for t in part.get("content", [])
            if t.get("type") == "output_text"
        )
    )


def claude(prompt):
    from local_keys import endpoint, OPUS
    model = OPUS
    url = endpoint(os.getenv("ANTHROPIC_BASE_URL") or "https://api.anthropic.com")
    from urllib.parse import urlsplit
    if urlsplit(url).hostname == "api-lb.cubence.ai" or os.getenv("REAL2SIM_CLAUDE_CODE") == "1":
        from opus_client import message
        return json.loads(message(prompt).removeprefix("```json").removesuffix("```").strip())
    headers = {"anthropic-version": "2023-06-01"}
    if os.getenv("ANTHROPIC_AUTH_TOKEN"):
        headers["Authorization"] = "Bearer " + secret("ANTHROPIC_AUTH_TOKEN")
    else:
        headers["x-api-key"] = secret("ANTHROPIC_API_KEY")
    r = post(
        url, headers,
        dict(
            model=model, max_tokens=1600, messages=[dict(role="user", content=prompt)]
        ),
    )
    if r.get("stop_reason") != "end_turn":
        raise RuntimeError("Incomplete Claude review")
    text = "".join(t["text"] for t in r["content"] if t["type"] == "text").strip()
    return json.loads(text.removeprefix("```json").removesuffix("```").strip())
