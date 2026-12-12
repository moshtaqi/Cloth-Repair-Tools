"""Build the HDAs.

    hython build.py [output folder]

Without a folder they go to ./otls. Point HOUDINI_OTLSCAN_PATH there, or copy
them into your Houdini preferences' otls folder.
"""

import os
import sys

ROOT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, ROOT)

from clothrepair import body, collider, common, folds, layers  # noqa: E402

MODULES = (collider, body, layers, folds)


def build_all(folder):
    os.makedirs(folder, exist_ok=True)
    return [common.publish(module, folder) for module in MODULES]


if __name__ == "__main__":
    for built in build_all(sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "otls")):
        print("built", built)
