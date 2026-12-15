"""Shared host identities and FXP2 transaction bounds for Nikon Z8 LiveDebug; no device access."""
import re

PROFILES = {
    'zr-c110': (('ZR',), ('1.10', 'V1.10')),
    'z8-c311': (
        ('Z 8', 'Z8', 'NIKON Z 8', 'NIKON Z8', 'Nikon Z 8', 'Nikon Z8'),
        (
            '3.11', 'V3.11', '03.11', 'V03.11', 'C 3.11',
            '4.06', 'V4.06', '4.07', 'V4.07', '4.08', 'V4.08', '4.09', 'V4.09',
            '4.10', 'V4.10', '4.11', 'V4.11', '4.12', 'V4.12', '4.13', 'V4.13',
            '4.14', 'V4.14', '4.15', 'V4.15', '4.16', 'V4.16', '04.16', 'V04.16',
        ),
    ),
    'z9-c532': (('Z 9', 'Z9'), ('5.32', 'V5.32')),
}

_Z8_MODELS = {m.upper() for m in PROFILES['z8-c311'][0]}
_Z8_VER_RE = re.compile(r'^(?:[VC]\s*)?0?(?:3\.11|4\.\d{2})(?:\.[A-Za-z0-9_.-]+)?$', re.IGNORECASE)


def check_profile(profile):
    if profile not in ('auto', *PROFILES):
        raise ValueError('PTP profile must be auto or one of: ' + ', '.join(PROFILES))
    return profile


def identify(model, version, profile='auto'):
    check_profile(profile)
    m_clean = (model or '').strip()
    v_clean = (version or '').strip()
    if profile in ('auto', 'z8-c311') and m_clean.upper() in _Z8_MODELS and _Z8_VER_RE.match(v_clean):
        return 'z8-c311'
    for name, (models, versions) in PROFILES.items():
        if m_clean in models and v_clean in versions and profile in ('auto', name):
            return name
    raise ValueError(f'PTP model/firmware differs from selected profile: model={model!r} version={version!r}')


def nikon_interface(path):
    return bool(re.search(r'VID_04B0&PID_[0-9A-F]{4}(?:[&#\\]|$)', path.upper()))


# Read-only standard PTP Data-In opcodes permitted strictly with payload=None:
# 0x1001 GetDeviceInfo, 0x1004 GetStorageIDs, 0x1005 GetStorageInfo,
# 0x1014 GetDevicePropDesc, 0x1015 GetDevicePropValue.
# All Data-Out / camera-mutating standard PTP opcodes (e.g. 0x1016 SetDevicePropValue,
# 0x100E InitiateCapture, 0x100B DeleteObject) remain strictly rejected.
READONLY_STD_PTP_OPCODES = (0x1001, 0x1004, 0x1005, 0x1014, 0x1015)


def validate_transfer(opcode, params, payload, maximum):
    params = tuple(params)
    if (not isinstance(opcode, int) or len(params) > 5 or
            any(type(n) is not int or not 0 <= n < 1 << 32 for n in params)):
        raise ValueError('PTP parameters')
    if payload is not None:
        if opcode != 0x95e1 or maximum != 0 or not 32 <= len(payload) <= 1056:
            raise ValueError('invalid FXP2 submit')
    elif opcode in (0x95e0, 0x95e2, 0x95e3):
        if type(maximum) is not int or not 1 <= maximum <= 1056:
            raise ValueError('invalid FXP2 read')
    elif opcode in READONLY_STD_PTP_OPCODES:
        if type(maximum) is not int or not 1 <= maximum <= 4096:
            raise ValueError('invalid read-only PTP query')
    else:
        raise ValueError('invalid FXP2/PTP read opcode')
    return params
