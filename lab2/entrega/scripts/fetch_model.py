r"""
Fetch the pinned Lite 6 subset without cloning a repository or contacting a robot.

Notas de leitura (PT)
Verifica ou descarrega apenas o subconjunto upstream fixado pelo manifest. Confirma tamanho e
Git blob SHA-1 e escreve um relatório SHA-256; preserva a licença e não clona modelos/caches
desnecessários.
"""
from pathlib import Path
import hashlib
import json
import urllib.request

LAB = Path(__file__).resolve().parents[1]
MANIFEST = LAB / "config/model_manifest.json"
DESTINATION = LAB / "vendor" / "mujoco_menagerie"

def main():
    r"""
    Notas de leitura (PT)
    Verifica ou descarrega apenas o subconjunto upstream fixado pelo manifest. Confirma tamanho
    e Git blob SHA-1 e escreve um relatório SHA-256; preserva a licença e não clona
    modelos/caches desnecessários.
    """
    manifest = json.loads(MANIFEST.read_text(encoding="utf-8-sig"))
    records = []
    for entry in manifest["files"]:
        relative = Path(entry["path"])
        if relative.is_absolute() or ".." in relative.parts:
            raise ValueError("Unsafe manifest path")
        target = DESTINATION / relative
        url = (
            "https://raw.githubusercontent.com/google-deepmind/mujoco_menagerie/"
            + manifest["revision"] + "/" + relative.as_posix()
        )
        data = target.read_bytes() if target.exists() else urllib.request.urlopen(url, timeout=60).read()
        blob = b"blob " + str(len(data)).encode("ascii") + b"\0" + data
        if len(data) != entry["size"] or hashlib.sha1(blob).hexdigest() != entry["git_blob_sha1"]:
            raise ValueError(f"Upstream content mismatch: {relative}")
        if not target.exists():
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(data)
        records.append({"path": relative.as_posix(), "sha256": hashlib.sha256(data).hexdigest()})
        print(f"Verified {relative}", flush=True)
    report = {"revision": manifest["revision"], "files": records}
    (LAB / "config/model_checksums.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(f"Verified {len(records)} pinned files; licenses retained.")

if __name__ == "__main__":
    main()

