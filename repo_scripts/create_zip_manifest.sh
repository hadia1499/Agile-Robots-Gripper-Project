#!/usr/bin/env bash
# create_zip_manifest.sh — generate metadata.json (size + sha256 of every file)
# and package the repository into agile-robots-gripper-project.zip.
set -euo pipefail
cd "$(dirname "$0")/.."
python3 - <<'PY'
import os, json, hashlib, time
root="."; files=[]
skip={".git","__pycache__",".ipynb_checkpoints"}
for dp,dn,fn in os.walk(root):
    dn[:]=[d for d in dn if d not in skip]
    for f in fn:
        if f=="metadata.json": continue
        p=os.path.join(dp,f); rel=os.path.relpath(p,root)
        b=open(p,"rb").read()
        files.append({"path":rel,"size_bytes":len(b),
                      "sha256":hashlib.sha256(b).hexdigest()})
files.sort(key=lambda x:x["path"])
meta={"project":"agile-robots-gripper-project",
      "generated":time.strftime("%Y-%m-%dT%H:%M:%SZ",time.gmtime()),
      "file_count":len(files),
      "total_size_bytes":sum(f["size_bytes"] for f in files),
      "files":files}
json.dump(meta,open("metadata.json","w"),indent=2)
print(f"metadata.json: {len(files)} files, "
      f"{meta['total_size_bytes']/1e6:.2f} MB")
PY
cd ..
rm -f agile-robots-gripper-project.zip
zip -rq agile-robots-gripper-project.zip agile-robots-gripper-project \
    -x "*/__pycache__/*" "*/.ipynb_checkpoints/*"
echo "wrote agile-robots-gripper-project.zip"
