"""Shared host identities and FXP2 / PTP transaction bounds for Nikon Z8 LiveDebug & HIL Autotest."""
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

# Read-only standard PTP Data-In opcodes permitted strictly with payload=None:
# 0x1001 GetDeviceInfo, 0x1004 GetStorageIDs, 0x1005 GetStorageInfo,
# 0x1014 GetDevicePropDesc, 0x1015 GetDevicePropValue.
READONLY_STD_PTP_OPCODES = (0x1001, 0x1004, 0x1005, 0x1014, 0x1015)

# Permanently forbidden destructive opcodes (even in active HIL control mode):
# 0x100F = FormatStore (never permitted under any circumstances).
FORBIDDEN_OPCODES = frozenset({0x100F})

# DeleteObject (0x100B) is admitted ONLY when both allow_control=True AND allow_delete=True,
# and caller-side NikonController further restricts deletion strictly to newly created test handles.
DELETE_OPCODE = 0x100B

# Active HIL control opcodes (admitted ONLY when allow_control=True):
CONTROL_NODATA_OPCODES = frozenset({
    0x100A,  # ResetDevicePropValue
    0x100E,  # InitiateCapture
    0x90C0,  # InitiateCaptureRecInSdram
    0x90C1,  # AfDrive
    0x90C2,  # ChangeCameraMode
    0x90C3,  # DeleteImagesInSdram
    0x90C4,  # GetLargeThumb (also Data-In on some bodies)
    0x90C8,  # DeviceReady
    0x9201,  # StartLiveView
    0x9202,  # EndLiveView
    0x9205,  # ChangeAfArea
    0x9206,  # AfDriveCancel
    0x9207,  # InitiateCaptureRecInMedia
    0x920A,  # StartMovieRecInCard
    0x920B,  # EndMovieRec
    0x9428,  # InitiateCaptureRecInMediaEx / vendor trigger
    0x9435,  # ChangeApplicationMode
})

CONTROL_DATAIN_OPCODES = frozenset({
    0x1006,  # GetNumObjects
    0x1007,  # GetObjectHandles
    0x1008,  # GetObjectInfo
    0x1009,  # GetObject
    0x101B,  # GetPartialObject
    0x90C7,  # GetEvent
    0x9203,  # GetLiveViewImage
    0x920F,  # GetObjectPropsSupported / Nikon preview
    0x9400,  # GetEventEx / Nikon high-speed pull
})

CONTROL_DATAOUT_OPCODES = frozenset({
    0x1016,  # SetDevicePropValue
    0x9204,  # MfDrive / Nikon vendor Data-Out
})

MAX_CONTROL_READ = 36 * 1024 * 1024  # 36 MiB (45.7 MP JPEG / partial NEF pull)
MAX_CONTROL_WRITE = 4096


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


def validate_transfer(opcode, params, payload, maximum, *, allow_control=False, allow_delete=False):
    params = tuple(params)
    if (not isinstance(opcode, int) or len(params) > 5 or
            any(type(n) is not int or not 0 <= n < 1 << 32 for n in params)):
        raise ValueError('PTP parameters')

    if opcode in FORBIDDEN_OPCODES:
        raise ValueError(f'Forbidden destructive PTP opcode 0x{opcode:04x} (FormatStore)')

    if payload is not None:
        if opcode == 0x95e1:
            if maximum != 0 or not 32 <= len(payload) <= 1056:
                raise ValueError('invalid FXP2 submit')
            return params
        if allow_control and opcode in CONTROL_DATAOUT_OPCODES:
            if maximum != 0 or not 1 <= len(payload) <= MAX_CONTROL_WRITE:
                raise ValueError('invalid PTP control write')
            return params
        raise ValueError('invalid FXP2 submit')

    # No-data command phase (payload is None and maximum == 0)
    if maximum == 0:
        if not allow_control:
            raise ValueError('invalid FXP2/PTP read opcode')
        if opcode == DELETE_OPCODE:
            if not allow_delete:
                raise ValueError('DeleteObject (0x100b) requires allow_delete=True')
            return params
        if opcode in CONTROL_NODATA_OPCODES:
            return params
        raise ValueError(f'opcode 0x{opcode:04x} not allowed as no-data control command')

    # Data-In read phase (payload is None and maximum > 0)
    if opcode in (0x95e0, 0x95e2, 0x95e3):
        if type(maximum) is not int or not 1 <= maximum <= 1056:
            raise ValueError('invalid FXP2 read')
    elif opcode in READONLY_STD_PTP_OPCODES:
        cap = 65536 if allow_control else 4096
        if type(maximum) is not int or not 1 <= maximum <= cap:
            raise ValueError('invalid read-only PTP query')
    elif allow_control and opcode in CONTROL_DATAIN_OPCODES:
        if type(maximum) is not int or not 1 <= maximum <= MAX_CONTROL_READ:
            raise ValueError('invalid PTP control read')
    else:
        raise ValueError('invalid FXP2/PTP read opcode')
    return params
