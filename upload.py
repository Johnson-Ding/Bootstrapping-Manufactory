"""One-shot loopback intake. No server-side path supplied by the client."""
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path
from threading import Thread
from tempfile import TemporaryDirectory
from time import monotonic
from urllib.parse import unquote
import secrets

PAGE="""<!doctype html><html lang="zh"><meta charset="utf-8"><meta name="referrer" content="no-referrer">
<title>Manufactory · 导入工位</title>
<style>body{background:#10232d;color:#eff6f7;font:17px/1.65 system-ui;margin:8vh auto;max-width:640px;padding:24px}small{color:#7fe1cf;letter-spacing:2px}p{color:#bbcad0}textarea,input,button{box-sizing:border-box;width:100%;border:1px solid #476273;padding:18px;border-radius:10px;background:#1d3441;color:white;font:inherit;margin:8px 0 22px}button{background:#89f0cc;color:#10232d;font-weight:bold;cursor:pointer}output{overflow-wrap:anywhere;color:#89f0cc}</style>
<small>MANUFACTORY / 01</small><h1>导入工位视频</h1>
<p>请只使用获准分享的画面，避开人员、文件和屏幕。原视频仅在本机临时处理。关键帧保存在本地，后续分析时会发送给所连接的模型。</p>
<form><label>视频 · MP4 或 MOV，最大 512 MiB<input required type=file accept=".mp4,.mov" id="clip"></label>
<label>工位说明和已知尺寸<textarea required maxlength="400" rows="3" placeholder="例如工作台宽 1.8 米，机器人站在长边中央。" id="brief"></textarea></label>
<button>提取关键帧</button></form><output></output>
<script>document.querySelector("form").onsubmit=async e=>{e.preventDefault();const out=document.querySelector("output"),btn=document.querySelector("button");btn.disabled=true;out.textContent="正在本机处理…";try{let f=document.querySelector("#clip").files[0];let r=await fetch(location.pathname,{method:"POST",body:f,headers:{"X-Ext":f.name.split(".").pop().toLowerCase(),"X-Brief":encodeURIComponent(document.querySelector("#brief").value)}});out.textContent=await r.text();if(!r.ok)btn.disabled=false}catch{out.textContent="连接已关闭，请重新创建上传链接。"}};</script></html>"""

def start(ingest):
    token="/"+secrets.token_urlsafe(24)
    class Form(BaseHTTPRequestHandler):
        def log_message(self,*args):pass
        def setup(self):
            super().setup()
            self.connection.settimeout(60)
        def reply(self,code,body,mime="text/plain"):
            self.send_response(code)
            self.send_header("Content-Type",mime+"; charset=utf-8")
            self.send_header("Cache-Control","no-store")
            self.send_header("X-Frame-Options","DENY")
            self.end_headers()
            self.wfile.write(body.encode())
        def valid(self):
            return self.path==token and self.headers.get("Host")==host
        def do_GET(self):
            if not self.valid():return self.reply(404,"Invalid link")
            self.reply(200,PAGE,"text/html")
        def do_POST(self):
            if not self.valid() or self.headers.get("Origin")!="http://"+host:return self.reply(403,"Forbidden")
            ext=self.headers.get("X-Ext","")
            brief=unquote(self.headers.get("X-Brief","")).strip()
            length=self.headers.get("Content-Length","")
            if not length.isdigit() or len(length)>10 or not 0<int(length)<=512*1024**2 or ext not in ("mp4","mov") or not 0<len(brief)<=400:
                return self.reply(400,"请检查格式、大小和说明。")
            with TemporaryDirectory() as tmp:
                path=Path(tmp)/("video."+ext)
                left=int(length)
                with path.open("wb") as f:
                    while left:
                        chunk=self.rfile.read(min(1024**2,left))
                        if not chunk:return
                        left-=len(chunk)
                        f.write(chunk)
                with path.open("rb") as f:
                    if f.read(8)[4:] not in (b"ftyp",b"wide",b"moov",b"mdat"):return self.reply(400,"视频格式无效。")
                try:key=ingest(path,brief)
                except Exception:return self.reply(422,"抽帧失败，请检查视频和 FFmpeg 安装。")
            self.server.done=True
            self.reply(200,"已完成。请将此视频编号发回对话  "+key)
    srv=HTTPServer(("127.0.0.1",0),Form)
    host="127.0.0.1:"+str(srv.server_port)
    srv.done=False
    srv.timeout=1
    def serve():
        until=monotonic()+900
        with srv:
            while not srv.done and monotonic()<until:srv.handle_request()
    Thread(target=serve,daemon=True).start()
    return "http://"+host+token
