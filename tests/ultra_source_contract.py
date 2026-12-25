"""Version-specific byte checks for files that diverged after Universal.

Universal's inverse transforms only apply to that lineage. The Ultra files
listed here are compared byte for byte, without applying an inverse transform.
The remaining files must still pass the original Universal contracts.
"""
from pathlib import Path
import hashlib,json
root=Path(__file__).resolve().parents[1]
manifest=json.loads((root/'tests/fixtures/ultra_source_sha256.json').read_text())

def verify_ultra_file(name,data):
    if not (root/'Tesla-P4CAN-Ultra.ino').exists() or name not in manifest['files']:
        return False
    if hashlib.sha256(data).hexdigest()!=manifest['files'][name]:
        raise AssertionError(f'{name}: differs from the reviewed Ultra snapshot')
    return True
