# Load the figure-8 page against a minimal mock ESP32 and check: no JavaScript exceptions, the race start posts the options.
import json,threading,sys
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from urllib.parse import urlparse,parse_qs
page=open(sys.argv[1]).read().split('R"HTML(',1)[1].rsplit(')HTML"',1)[0];posts=[]
tel='{"N":221,"M":0,"TS":0,"ID":0,"L":100,"C":100,"R":100,"GY":1,"UV":60,"UT":5000,"FC":0,"PL":0,"PR":0,"RN":1,"GN":1,"ZR":0,"IM":1,"CB":0,"GL":0,"GF":0,"SG":0,"LP":0,"LT":3,"RD":0,"OV":0,"OT":20,"OS":20,"OL":65,"OR":20,"OA":90,"OD":2,"Z":0,"CV":60,"SN":0,"SA":0,"BV":78,"A5":0,"US":-1,"BR":1}'
class H(BaseHTTPRequestHandler):
    def log_message(self,*a):pass
    def send(self,c,b,t='application/json'):
        b=b.encode();self.send_response(c);self.send_header('Content-Type',t);self.send_header('Access-Control-Allow-Origin','*');self.send_header('Content-Length',str(len(b)));self.end_headers();self.wfile.write(b)
    def do_GET(self):
        u=urlparse(self.path).path
        if self.server.server_port==81:return self.send(204,'','text/plain')
        if u in('/','/traffic'):return self.send(200,page,'text/html')
        if u=='/traffic-settings':return self.send(200,'{"SC":25,"BL":600,"BH":1023,"RA":180,"SA":360,"CT":1500,"GS":0,"CS":70,"RS":0,"DS":40,"RP":100,"RPS":0,"RPL":0,"WST":0,"SDC":20,"CWS":0,"CDC":30,"applied":1}')
        if u=='/traffic-status':return self.send(200,'{"esp_ms":5000,"firmware":"F8 race","telemetry":'+tel+',"uno":'+tel+'}')
        if u=='/map-log':return self.send(200,'#next=0 oldest=0 lines=0\n','text/plain')
        return self.send(200,'{}')
    def do_POST(self):
        n=int(self.headers.get('Content-Length',0));posts.append((self.path,parse_qs(self.rfile.read(n).decode())));self.send(200,'OK','text/plain')
for port in (8080,81):
    s=ThreadingHTTPServer(('127.0.0.1',port),H);threading.Thread(target=s.serve_forever,daemon=True).start()
from playwright.sync_api import sync_playwright
with sync_playwright() as p:
    b=p.chromium.launch();pg=b.new_page();errs=[];pg.on('pageerror',lambda e:errs.append(str(e)))
    pg.goto('http://localhost:8080/');pg.wait_for_timeout(3000)
    vis=pg.is_visible('#xGR') and pg.is_checked('#xGR')
    print(('PASS' if vis else 'FAIL'),'"Wait for the green light at the start" is shown and ticked (race start)')
    gone=all(pg.query_selector('#'+k) is None for k in ['xOT','xOL','xOA','xOS','xOJ','xOR','FC','followNow'])
    print(('PASS' if gone else 'FAIL'),'no detour-distance inputs and no target-following section (fixed in the car)')
    pg.evaluate("document.getElementById('startLine').disabled=false");pg.click('#startLine');pg.wait_for_timeout(2500)
    st=[q for u,q in posts if u=='/traffic-start']
    ok2=bool(st) and st[0].get('green')==['1'] and 'trig' not in st[0] and 'pass' not in st[0] and st[0].get('laps')==['3'] and st[0].get('aspd')==['160']
    print(('PASS' if ok2 else 'FAIL'),'Start posts green = 1, laps 3, moose detour speed 160, no detour distances',st[:1])
    ok=vis and gone and ok2
    print(('PASS' if not errs else 'FAIL'),'no JavaScript exceptions',errs[:3])
    b.close()
    sys.exit(0 if ok and not errs else 1)
