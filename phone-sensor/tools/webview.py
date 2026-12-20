#!/usr/bin/env python3
"""
webview.py : the rover's live page. Open http://<pi-name>.local:8080 on your phone or laptop.

Shows the 3 views (camera + depth, phone map, LiDAR-style map), the live status / preflight,
STOP / HOME / SAVE MAP buttons, free disk space and the recordings (download links).
Standard library only. The pictures are written by the other programs into --view-dir.
The page can only send: stop, home, savemap. It can never start any other motion.

  python3 tools/webview.py --view-dir /dev/shm/minuszero --rec-root recordings --port 8080
"""
import argparse
import html
import json
import os
import shutil
import socket
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PAGE = """<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>MINUSZERO rover</title>
<style>
body{margin:0;background:#111;color:#ddd;font-family:-apple-system,Segoe UI,Roboto,sans-serif}
header{display:flex;gap:10px;align-items:center;flex-wrap:wrap;padding:10px 12px;background:#000;position:sticky;top:0;z-index:2}
h1{font-size:18px;margin:0 12px 0 0;color:#fff}
button{font-size:17px;font-weight:600;border:0;border-radius:8px;padding:12px 20px;cursor:pointer}
#stop{background:#e02424;color:#fff;font-size:20px;padding:14px 34px}
#home{background:#1f8f3a;color:#fff} #save{background:#444;color:#fff}
#status{padding:8px 12px;font-family:ui-monospace,Menlo,monospace;font-size:13px;white-space:pre-wrap;background:#1b1b1b}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(320px,1fr));gap:8px;padding:8px}
.card{background:#1b1b1b;border-radius:10px;overflow:hidden}
.card h2{font-size:14px;margin:0;padding:8px 10px;color:#aaa;font-weight:500}
.card img{width:100%;display:block;min-height:120px;background:#222}
#pf td{padding:2px 8px} .ok{color:#4ade80} .bad{color:#f87171}
#rec{padding:8px 12px 30px} #rec a{color:#7dd3fc}
</style></head><body>
<header><h1>MINUSZERO rover</h1>
<button id="stop" onclick="cmd('stop')">STOP</button>
<button id="home" onclick="if(confirm('Drive back to the start?'))cmd('home')">HOME</button>
<button id="save" onclick="cmd('savemap')">SAVE MAP</button>
<span id="msg"></span></header>
<div id="status">waiting for the rover...</div>
<table id="pf"></table>
<div class="grid">
 <div class="card"><h2>Camera + depth</h2><img id="i_depth"></div>
 <div class="card"><h2>LiDAR-style map (rover, path, walls, sensor beams)</h2><img id="i_lidar"></div>
 <div class="card"><h2>Phone map (ARCore track, home marker)</h2><img id="i_phone"></div>
</div>
<div id="rec"></div>
<script>
function cmd(c){fetch('/cmd?c='+c,{method:'POST'}).then(r=>r.text()).then(t=>{document.getElementById('msg').textContent=t;setTimeout(()=>document.getElementById('msg').textContent='',2500)})}
function pic(id,name){const im=document.getElementById(id);const n=new Image();
 n.onload=()=>{im.src=n.src};n.src='/view/'+name+'?t='+Date.now()}
setInterval(()=>{pic('i_lidar','lidar.jpg');pic('i_depth','depth.jpg')},400);
setInterval(()=>pic('i_phone','phone.jpg'),1000);
setInterval(()=>fetch('/status.json').then(r=>r.json()).then(s=>{
 const age=s.time?(Date.now()/1000-s.time).toFixed(1):'?';
 document.getElementById('status').textContent=(s.mission?('MISSION: '+s.mission+'\\n'):'IDLE\\n')+(s.status||'')+
   (s.pose?('\\nposition x '+s.pose[0]+'  y '+s.pose[1]+' m  heading '+s.pose[2]+' deg'):'')+
   '\\nrecording: '+(s.rec_dir||'-')+'   (status '+age+' s old)';
 document.getElementById('pf').innerHTML=(!s.preflight_ok&&s.preflight)?('<tr><td colspan=3><b>PREFLIGHT, nothing moves yet</b></td></tr>'+
   s.preflight.map(p=>'<tr><td class="'+(p[1]?'ok':'bad')+'">'+(p[1]?'OK':'--')+'</td><td>'+p[0]+'</td><td>'+p[2]+'</td></tr>').join('')):'';
}).catch(()=>{document.getElementById('status').textContent='rover not answering (brain not running?)'}),700);
function recs(){fetch('/recordings').then(r=>r.text()).then(t=>document.getElementById('rec').innerHTML=t)}
recs();setInterval(recs,15000);
</script></body></html>"""


def human(n):
    for u in ("B", "KB", "MB", "GB"):
        if n < 1024:
            return f"{n:.0f} {u}"
        n /= 1024
    return f"{n:.1f} TB"


# lets other pages (e.g. mine-dashboard/) read /status.json and /view/*.jpg
CORS = {"Access-Control-Allow-Origin": "*"}


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def send(self, code, body, ctype="text/plain; charset=utf-8", extra=None):
        if isinstance(body, str):
            body = body.encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        for k, v in (extra or {}).items():
            self.send_header(k, v)
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        a = self.server.args
        u = urllib.parse.urlparse(self.path)
        if u.path == "/":
            return self.send(200, PAGE, "text/html; charset=utf-8")
        if u.path.startswith("/view/"):
            name = os.path.basename(u.path)
            if name not in ("depth.jpg", "lidar.jpg", "phone.jpg"):
                return self.send(404, "no", extra=CORS)
            try:
                with open(os.path.join(a.view_dir, name), "rb") as f:
                    return self.send(200, f.read(), "image/jpeg", CORS)
            except OSError:
                return self.send(404, "not yet", extra=CORS)
        if u.path == "/status.json":
            try:
                with open(os.path.join(a.view_dir, "status.json")) as f:
                    return self.send(200, f.read(), "application/json", CORS)
            except OSError:
                return self.send(200, json.dumps({}), "application/json", CORS)
        if u.path == "/recordings":
            return self.send(200, self.rec_html(), "text/html; charset=utf-8")
        if u.path.startswith("/rec/"):
            return self.serve_rec(urllib.parse.unquote(u.path[5:]))
        return self.send(404, "not found")

    def do_POST(self):
        u = urllib.parse.urlparse(self.path)
        if u.path != "/cmd":
            return self.send(404, "not found")
        c = urllib.parse.parse_qs(u.query).get("c", [""])[0].lower()
        if c not in ("stop", "home", "savemap"):
            return self.send(400, "not allowed")
        socket.socket(socket.AF_INET, socket.SOCK_DGRAM).sendto(c.encode(), ("127.0.0.1", self.server.args.cmd_port))
        return self.send(200, f"sent: {c}")

    def rec_html(self):
        root = self.server.args.rec_root
        try:
            du = shutil.disk_usage(root)
            out = [f"<h3>Recordings &nbsp; <small>{human(du.free)} free of {human(du.total)}</small></h3><ul>"]
            for d in sorted(os.listdir(root), reverse=True)[:30]:
                p = os.path.join(root, d)
                if not os.path.isdir(p):
                    continue
                files = sorted(os.listdir(p))
                links = " ".join(f'<a href="/rec/{urllib.parse.quote(d)}/{urllib.parse.quote(f)}">{html.escape(f)}</a>'
                                 for f in files if f.endswith((".mp4", ".png", ".csv")))
                size = sum(os.path.getsize(os.path.join(p, f)) for f in files)
                out.append(f"<li><b>{html.escape(d)}</b> ({human(size)}) &nbsp; {links}</li>")
            return "".join(out) + "</ul>"
        except OSError as e:
            return f"<h3>Recordings</h3><p>{html.escape(str(e))}</p>"

    def serve_rec(self, rel):
        root = os.path.realpath(self.server.args.rec_root)
        p = os.path.realpath(os.path.join(root, rel))
        if not p.startswith(root + os.sep) or not os.path.isfile(p):
            return self.send(404, "not found")
        ctype = {".mp4": "video/mp4", ".png": "image/png", ".csv": "text/csv"}.get(os.path.splitext(p)[1], "application/octet-stream")
        size = os.path.getsize(p)
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(size))
        self.send_header("Content-Disposition", f'inline; filename="{os.path.basename(p)}"')
        self.end_headers()
        with open(p, "rb") as f:
            shutil.copyfileobj(f, self.wfile, 1 << 20)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--view-dir", default="/dev/shm/minuszero")
    ap.add_argument("--rec-root", default="recordings")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--cmd-port", type=int, default=5019)
    a = ap.parse_args()
    os.makedirs(a.view_dir, exist_ok=True)
    os.makedirs(a.rec_root, exist_ok=True)
    srv = ThreadingHTTPServer(("0.0.0.0", a.port), Handler)
    srv.args = a
    print(f"live page: http://{socket.gethostname()}.local:{a.port}  (or http://<pi-ip>:{a.port})", flush=True)
    srv.serve_forever()


if __name__ == "__main__":
    main()
