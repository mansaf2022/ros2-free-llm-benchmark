"""Make the source tree importable for plain ``pytest`` runs.

``colcon test`` already puts the installed package on ``PYTHONPATH``, but
running ``pytest`` straight from the package directory does not. Adding the
package root here makes both work the same way.
"""

import os
import sys

_PACKAGE_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _PACKAGE_ROOT not in sys.path:
    sys.path.insert(0, _PACKAGE_ROOT)
