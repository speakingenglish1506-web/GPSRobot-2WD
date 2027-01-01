import json
import urllib.request
import urllib.parse
import urllib.error
import getpass

api_key = input("Nhap API Key: ").strip()

database = "https://gpsrobot-bccf2-default-rtdb.asia-southeast1.firebasedatabase.app"

email = input("Nhap email laptop: ").strip()
password = getpass.getpass("Nhap mat khau: ")

def request(url, method="GET", data=None):
    body = json.dumps(data).encode() if data is not None else None
    req = urllib.request.Request(
        url, data=body, method=method,
        headers={"Content-Type": "application/json"}
    )
    with urllib.request.urlopen(req, timeout=15) as response:
        return json.loads(response.read())

try:
    auth = request(
        "https://identitytoolkit.googleapis.com/v1/accounts:signInWithPassword?key=" + api_key,
        "POST",
        {
            "email": email,
            "password": password,
            "returnSecureToken": True
        }
    )

    print("[OK] Dang nhap thanh cong")

    url = database + "/connection_test.json?" + urllib.parse.urlencode({
        "auth": auth["idToken"]
    })

    data = {
        "device": "Laptop ROS 2",
        "status": "connected"
    }

    request(url, "PUT", data)
    print("[OK] Gui du lieu thanh cong")

    result = request(url)

    if result == data:
        print("[OK] Nhan du lieu thanh cong")
        print("[OK] FIREBASE CONNECTED")
    else:
        print("[LOI] Du lieu khong khop")

except urllib.error.HTTPError as e:
    print("[LOI] HTTP:", e.code)
    print(e.read().decode())
except Exception as e:
    print("[LOI]", type(e).__name__)
