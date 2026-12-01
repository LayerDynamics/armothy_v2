"""One local Fusion endpoint for direct Codex and plugin launches."""
import os
import tomllib
from urllib.parse import urlsplit
from policy import ROOT


def validate_local_endpoint(url):
    parsed=urlsplit(url)
    if (parsed.scheme!='http' or parsed.hostname not in ('127.0.0.1','localhost','::1')
            or parsed.path!='/mcp' or parsed.username or parsed.password
            or parsed.query or parsed.fragment or not parsed.port):
        raise ValueError('Fusion MCP must use a local HTTP loopback URL with an explicit port and /mcp path')
    return url


def endpoint():
    url=os.environ.get('FUSION_MCP_URL')
    if not url:
        config=ROOT/'.codex/config.toml'
        data=tomllib.loads(config.read_text()) if config.exists() else {}
        url=data.get('mcp_servers',{}).get('fusion-reliable',{}).get('env',{}).get('FUSION_MCP_URL')
    return validate_local_endpoint(url or 'http://127.0.0.1:27182/mcp')
