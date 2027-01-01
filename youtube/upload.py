"""Uploads films to YouTube with the texts from a list such as youtube/joints.json. Needs only Python.

python3 youtube/upload.py --key                                     type in client ID and client secret once (or save the file from Google as client.json)
python3 youtube/upload.py --login                                   sign in once in the browser
python3 youtube/upload.py youtube/joints.json                       only shows what would be uploaded
python3 youtube/upload.py youtube/joints.json revolute --upload     uploads these films (no name: all), public unless the list or --privacy says otherwise
python3 youtube/upload.py youtube/joints.json revolute --texts      shows which descriptions on YouTube differ from the list; with --upload it changes them, and nothing else

The sign-in key (client.json) and what is remembered are in ~/.config/robotics-in-motion, never in this folder. A film that was uploaded once is not uploaded again, and a film that is only a part of a longer one (youtube/group.py) is not uploaded alone.
Every film goes into the playlist from youtube/playlist.json, in the order of the uploads; the playlist is made with the first film."""
import argparse, base64, getpass, hashlib, http.server, json, os, re, secrets, sys, time, urllib.error, urllib.parse, urllib.request, webbrowser
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); HOME = os.path.expanduser("~/.config/robotics-in-motion"); KEY, TOKEN, DONE, LISTED = (os.path.join(HOME, n) for n in ("client.json", "token.json", "uploaded.json", "playlist.json"))
SCOPE = "https://www.googleapis.com/auth/youtube"      # upload alone is not enough for playlists
API = "https://www.googleapis.com/youtube/v3/"
TOKENS = "https://oauth2.googleapis.com/token"

def load(path, other=None): return json.load(open(path)) if os.path.exists(path) else other
def save(path, data):
    with os.fdopen(os.open(path + ".new", os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600), "w") as f: json.dump(data, f, indent=2)
    os.replace(path + ".new", path)
def ask(url, data=None, head={}, method=None):
    try: return urllib.request.urlopen(urllib.request.Request(url, data, head, method=method), timeout=600)
    except urllib.error.HTTPError as e: sys.exit(f"Google says {e.code}: {e.read().decode(errors='replace')[:1500]}")
def tokens(**fields): return json.load(ask(TOKENS, urllib.parse.urlencode(fields).encode()))
def key():
    k = load(KEY) or sys.exit(f"The sign-in key is missing: {KEY}"); return k.get("installed") or sys.exit("The sign-in key is not of the type 'Desktop app'.")

def type_key():
    i = input("Client ID: ").strip(); s = getpass.getpass("Client secret (stays invisible): ").strip()
    if not i.endswith(".apps.googleusercontent.com"): sys.exit("A client ID ends with .apps.googleusercontent.com. Nothing was saved.")
    if not s: sys.exit("The client secret is empty. Nothing was saved.")
    os.makedirs(HOME, mode=0o700, exist_ok=True); save(KEY, {"installed": {"client_id": i, "client_secret": s}}); print("Saved:", KEY)

def login():
    k, state, proof, got = key(), secrets.token_urlsafe(24), secrets.token_urlsafe(64), {}
    class Answer(http.server.BaseHTTPRequestHandler):
        def do_GET(self):
            q = dict(urllib.parse.parse_qsl(urllib.parse.urlparse(self.path).query)); ok = secrets.compare_digest(q.get("state", ""), state)
            if ok: got.update(q)
            self.send_response(200 if ok else 400); self.end_headers(); self.wfile.write(b"Done. You can close this window." if ok else b"Not expected.")
        def log_message(self, *a): pass
    s = http.server.HTTPServer(("127.0.0.1", 0), Answer); back = f"http://127.0.0.1:{s.server_port}"
    url = "https://accounts.google.com/o/oauth2/v2/auth?" + urllib.parse.urlencode(dict(client_id=k["client_id"], redirect_uri=back, response_type="code", scope=SCOPE, state=state, access_type="offline", prompt="consent", code_challenge_method="S256", code_challenge=base64.urlsafe_b64encode(hashlib.sha256(proof.encode()).digest()).rstrip(b"=").decode()))
    print("Your browser opens. Choose the account and channel that the films belong to."); webbrowser.open(url)
    while not got: s.handle_request()
    if "code" not in got: sys.exit(f"No permission: {got.get('error')}")
    t = tokens(client_id=k["client_id"], client_secret=k["client_secret"], code=got["code"], code_verifier=proof, grant_type="authorization_code", redirect_uri=back); save(TOKEN, {"refresh_token": t["refresh_token"]}); print("Signed in.")

def upload(film, access):
    path = os.path.join(ROOT, with_voice(film)); body = {"snippet": {"title": film["title"], "description": film["description"], "tags": film["tags"], "categoryId": "27", "defaultLanguage": "en"}, "status": {"privacyStatus": film["privacy"], "selfDeclaredMadeForKids": False}}      # 27: education
    r = ask("https://www.googleapis.com/upload/youtube/v3/videos?uploadType=resumable&part=snippet,status", json.dumps(body).encode(), {"Authorization": "Bearer " + access, "Content-Type": "application/json; charset=UTF-8", "X-Upload-Content-Type": "video/mp4", "X-Upload-Content-Length": str(os.path.getsize(path))})
    return json.load(ask(r.headers["Location"], open(path, "rb").read(), {"Authorization": "Bearer " + access, "Content-Type": "video/mp4"}, "PUT"))

def call(what, part, body, access): return json.load(ask(f"{API}{what}?part={part}", json.dumps(body).encode(), {"Authorization": "Bearer " + access, "Content-Type": "application/json; charset=UTF-8"}))
def into_playlist(videos, access):
    """Makes the playlist if there is none yet and adds the videos that are not in it."""
    p, l = json.load(open(os.path.join(ROOT, "youtube/playlist.json"))), load(LISTED, {"videos": []})
    if "id" not in l: l["id"] = call("playlists", "snippet,status", {"snippet": {"title": p["title"], "description": p["description"], "defaultLanguage": "en"}, "status": {"privacyStatus": p["privacy"]}}, access)["id"]; save(LISTED, l)
    for v in videos:
        if v not in l["videos"]: call("playlistItems", "snippet", {"snippet": {"playlistId": l["id"], "resourceId": {"kind": "youtube#video", "videoId": v}}}, access); l["videos"].append(v); save(LISTED, l)
    print(f"Playlist: https://www.youtube.com/playlist?list={l['id']}   {len(l['videos'])} films")

def with_voice(film):
    """The version of a film that speaks (youtube/voice.py), if there is a text for it."""
    n = os.path.splitext(os.path.basename(film["film"]))[0]; return f"films/voice/{n}-af_heart.mp4" if "voice" in film else film["film"]

def new_texts(films, done, access, change):
    """Puts the descriptions of the list on YouTube, for films that are there already. Title, tags and the rest stay as they are on YouTube."""
    for f in films:
        if f["film"] not in done: continue
        v = json.load(ask(f"{API}videos?part=snippet&id={done[f['film']]}", head={"Authorization": "Bearer " + access}))["items"]
        if not v: print(f"{f['film']}: not found on YouTube"); continue
        now = v[0]["snippet"]; same = now["description"].strip() == f["description"].strip()
        if not same and change:
            body = {"id": v[0]["id"], "snippet": {k: now[k] for k in ("title", "tags", "categoryId", "defaultLanguage", "defaultAudioLanguage") if k in now} | {"description": f["description"]}}
            json.load(ask(f"{API}videos?part=snippet", json.dumps(body).encode(), {"Authorization": "Bearer " + access, "Content-Type": "application/json; charset=UTF-8"}, "PUT"))
        print(f"{os.path.basename(f['film']):26} https://youtu.be/{v[0]['id']}   " + ("the same" if same else "changed" if change else f"would change, {len(now['description'])} to {len(f['description'])} letters"))

def dead_links(films):
    bad = []
    for u in sorted({u for f in films for u in re.findall(r"https://\S+", f["description"])}):
        try: urllib.request.urlopen(urllib.request.Request(u, headers={"User-Agent": "Mozilla/5.0"}), timeout=20).close()
        except Exception as e: bad.append(f"{u} ({e})")
    return bad

if __name__ == "__main__":
    a = argparse.ArgumentParser(); a.add_argument("list", nargs="?"); a.add_argument("names", nargs="*"); a.add_argument("--key", action="store_true"); a.add_argument("--login", action="store_true"); a.add_argument("--upload", action="store_true"); a.add_argument("--privacy", choices=("public", "unlisted", "private")); a.add_argument("--texts", action="store_true"); a.add_argument("--dead-links-ok", action="store_true"); o = a.parse_args()
    if o.key: type_key()
    if o.login: login()
    if o.key or o.login: sys.exit()
    if not o.list: a.error("which list?")
    name = lambda f: os.path.splitext(os.path.basename(f["film"]))[0]; films = json.load(open(o.list)); unknown = set(o.names) - {name(f) for f in films}
    if unknown: sys.exit(f"Not in the list: {', '.join(sorted(unknown))}")
    done = load(DONE, {}); todo = []
    if o.texts:
        films = [f for f in films if "part_of" not in f and f.get("description") and (not o.names or name(f) in o.names)]; bad = dead_links(films) if o.upload else []
        if bad and not o.dead_links_ok: sys.exit("Stopped, nothing was changed. These links do not work: " + ", ".join(bad))
        k = key(); t = load(TOKEN) or sys.exit("Sign in first: --login"); new_texts(films, done, tokens(client_id=k["client_id"], client_secret=k["client_secret"], refresh_token=t["refresh_token"], grant_type="refresh_token")["access_token"], o.upload); sys.exit()
    for f in films:
        if o.names and name(f) not in o.names: continue
        if "part_of" in f: print(f"{name(f):12} is a part of {f['part_of']}, so it is not uploaded alone"); continue
        f["privacy"] = o.privacy or f.get("privacy", "public"); there = os.path.exists(os.path.join(ROOT, with_voice(f))); print(f"{name(f):12} {f['privacy']:9} {f['title']}   " + (f"already uploaded: https://youtu.be/{done[f['film']]}" if f["film"] in done else f"ready: {with_voice(f)}" if there else "film is missing"))
        if there and f["film"] not in done: todo.append(f)
    bad = dead_links(todo)
    for b in bad: print("Link does not work:", b)
    if not o.upload: print("Nothing was uploaded (add --upload)."); sys.exit()
    if bad and not o.dead_links_ok: sys.exit("Stopped because of the links. Nothing was uploaded.")
    if todo or set(done.values()) - set(load(LISTED, {"videos": []})["videos"]):
        k = key(); t = load(TOKEN) or sys.exit("Sign in first: --login"); access = tokens(client_id=k["client_id"], client_secret=k["client_secret"], refresh_token=t["refresh_token"], grant_type="refresh_token")["access_token"]
        for f in todo: v = upload(f, access); done[f["film"]] = v["id"]; save(DONE, done); print(f"{name(f)}: https://youtu.be/{v['id']}   YouTube says: {v['status']['privacyStatus']}")
        into_playlist(list(done.values()), access)
