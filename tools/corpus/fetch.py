"""Download the six open test models (alecjacobson/common-3d-test-models) to ./download, then
convert them to ./parts with convert.py.

    python fetch.py
"""
import subprocess
import sys
import urllib.request
from pathlib import Path

HERE = Path(__file__).parent
URL = "https://raw.githubusercontent.com/alecjacobson/common-3d-test-models/master/data/{}.obj"
MODELS = ["stanford-bunny", "armadillo", "teapot", "spot", "fandisk", "rocker-arm"]

if __name__ == "__main__":
    (HERE / "download").mkdir(exist_ok=True)
    (HERE / "parts").mkdir(exist_ok=True)
    for name in MODELS:
        dest = HERE / "download" / f"{name}.obj"
        if not dest.exists():
            urllib.request.urlretrieve(URL.format(name), dest)
    subprocess.run([sys.executable, str(HERE / "convert.py"), str(HERE)], check=True)
