"""Shared naming for the RobotBaseH743 clone: nets, values, footprint overrides, UUIDs."""
import uuid

NS = uuid.UUID('6f1c2a52-6d3e-4c47-9a7e-2b8f0c5d1e01')


def sym_uuid(ref):
    return str(uuid.uuid5(NS, 'sym:' + ref))


POWER = {'GND', '+3.3V', '+3.3VA', 'VBUS', 'VMOT'}
AUTONAME = {   # KiCad auto-named nets in the original -> readable local label
    'Net-(D2-A)': 'USB_VBUS_IN',
    'Net-(D4-A)': 'VIN_5V',
    'Net-(D3-A)': 'VMOT_IN',
    'Net-(MPU6050-REGOUT)': 'MPU_REGOUT',
    'Net-(MPU6050-CPOUT)': 'MPU_CPOUT',
    'Net-(C20-Pad2)': 'VCAP1',
    'Net-(C21-Pad2)': 'VCAP2',
    'unconnected-(J1-Shield-Pad6)': 'USB_SHIELD',
}


def net_kind(orig):
    """Return (kind, label_text, pcb_net_name). kind in power|global|local|nc."""
    if orig in AUTONAME:
        return ('local', AUTONAME[orig], '/' + AUTONAME[orig])
    if not orig or orig == 'N/C' or orig.startswith('unconnected-'):
        return ('nc', None, '')
    if orig in POWER:
        return ('power', orig, orig)
    if orig in AUTONAME:
        return ('local', AUTONAME[orig], '/' + AUTONAME[orig])
    if orig.startswith('/'):
        return ('local', orig[1:], orig)
    return ('global', orig, orig)


def pcb_net(orig):
    return net_kind(orig)[2]


# footprint choice overrides (lib, name, pad renames)
FP_OVERRIDE = {
    'J1': ('Connector_USB', 'USB_Micro-B_Wuerth_629105150521', {}),
    'U4': ('Package_SO', 'SSOP-24_5.3x8.2mm_P0.65mm', {}),
    'D1': ('LED_SMD', 'LED_0805_2012Metric', {}),
}

# Values. Passive values are NOT in the Gerbers: datasheet-typical assumptions, to verify on the board.
VALUES = {
    'U1': 'STM32H743VGTx', 'U2': 'AMS1117-3.3', 'U4': 'TB6612FNG', 'MPU6050': 'MPU-6050',
    'C112972': '16MHz', 'J1': 'USB_B_Micro', 'SW1': 'BOOT0', 'FB1': 'Ferrite_Bead',
    'D1': 'LED', 'D2': 'Schottky', 'D3': 'Schottky', 'D4': 'Schottky',
    'R1': '10k', 'R2': '1k', 'R3': '1.5k', 'R4': '4.7k', 'R5': '4.7k',
    'C11': '20pF', 'C12': '20pF', 'C13': '10uF', 'C14': '10uF', 'C23': '10uF', 'C25': '10uF',
    'C17': '100nF', 'C18': '2.2nF', 'C20': '2.2uF', 'C21': '2.2uF', 'C7': '1uF',
}


def value(ref):
    if ref in VALUES:
        return VALUES[ref]
    if ref.startswith('C'):
        return '100nF'
    if ref.startswith('H') and ref[1:].isdigit():
        return 'MountingHole'
    return ref


# Gerber pin numbers renamed to the KiCad 10 library convention (symbol + footprint use "SH")
PIN_RENAME = {('J1', '6'): 'SH'}


def pin_name(ref, pin):
    return PIN_RENAME.get((ref, pin), pin)
