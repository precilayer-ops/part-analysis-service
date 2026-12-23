"""Usage: python -m featrec <input.stp> <output.json> [-image] [-gltf] [-gltfWithColors]

Takes the same options as the Quaoar SDK's asiCncExe; options it does not
know are ignored. -image writes <output>.png, -gltf <output>_<part>_<body>.glb
and _dfm.glb, -gltfWithColors <output>_<part>_<body>_colored.glb.
"""
import json
import sys

from .pipeline import inspect_file


def main(argv):
    files = [a for a in argv if not a.startswith("-")]
    if len(files) < 2 or not files[1].endswith(".json"):
        print(__doc__)
        return 2
    src, dst = files[0], files[1]
    doc = inspect_file(src, dst[:-len(".json")], image="-image" in argv,
                       gltf="-gltf" in argv, gltf_colors="-gltfWithColors" in argv)
    with open(dst, "w") as fh:
        json.dump(doc, fh, indent=2)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
