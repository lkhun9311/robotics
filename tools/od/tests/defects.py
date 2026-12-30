# SPDX-License-Identifier: Apache-2.0
"""Deliberately broken copies of the drive EDS, one defect per copy.

Each defect edits a parsed copy of the real EDS and then checks that its edit changed what it
meant to change, so a renamed section can never turn a defect into a silent no-op.
"""
import configparser
import pathlib

EDS = pathlib.Path(__file__).resolve().parents[3] / "config" / "od" / "vdrive_arm.eds"


def _read(path=EDS):
    cfg = configparser.ConfigParser(interpolation=None, comment_prefixes=(";", "#"))
    cfg.optionxform = str
    cfg.read(path)
    return cfg


def _set(cfg, section, key, value):
    assert cfg.has_option(section, key), f"defect targets missing [{section}] {key}"
    assert cfg[section][key] != value, f"defect leaves [{section}] {key} unchanged"
    cfg[section][key] = value


def map_72_bits(cfg):
    # A fourth RPDO1 entry: an 8-bit UNSIGNED8 dummy after the 64 bits already mapped.
    _set(cfg, "1600", "SubNumber", "5")
    _set(cfg, "1600sub0", "DefaultValue", "4")
    assert not cfg.has_section("1600sub4")
    cfg["1600sub4"] = {
        "ParameterName": "RPDO1 mapping entry 4",
        "DataType": "0x0007",
        "AccessType": "ro",
        "DefaultValue": "0x00050008",
        "PDOMapping": "0",
    }
    assert not cfg.has_section("DummyUsage")
    cfg["DummyUsage"] = {"Dummy0005": "1"}


def unmappable_mapped(cfg):
    # TPDO1 maps 0x2030:05 drive_flags, which the EDS declares not PDO-mappable.
    _set(cfg, "1A00sub3", "DefaultValue", "0x20300510")


def read_only_in_rpdo(cfg):
    # RPDO1 maps 0x6064 position actual value (ro, TPDO-mappable only) instead of 0x607A.
    _set(cfg, "1600sub1", "DefaultValue", "0x60640020")


def missing_1018_sub1(cfg):
    assert cfg.remove_section("1018sub1"), "defect targets missing [1018sub1]"


def nodeid_suffix_form(cfg):
    # The form Lely dcf-tools 2.3.5 cannot parse (E3 gate, check 3).
    _set(cfg, "1014", "DefaultValue", "0x80+$NODEID")


def mapping_gap(cfg):
    # RPDO1 drops mapping entry 2 and lowers SubNumber to match, so the object itself stays consistent.
    assert cfg.remove_section("1600sub2"), "defect targets missing [1600sub2]"
    _set(cfg, "1600", "SubNumber", "3")


def node_relative_mapping_count(cfg):
    # RPDO1's entry count becomes $NODEID+3, which is 4 at node 1, but only entries 1-3 exist.
    _set(cfg, "1600sub0", "DefaultValue", "$NODEID+3")


def node_relative_mapping_entry(cfg):
    # RPDO1 entry 2 becomes $NODEID+0x20200110, which is 0x20200111 at node 1: 17 bits of a 16-bit object.
    _set(cfg, "1600sub2", "DefaultValue", "$NODEID+0x20200110")


def mapping_count_too_large(cfg):
    # RPDO1 claims 65536 mapping entries, far above the CANopen maximum of 64.
    _set(cfg, "1600sub0", "DefaultValue", "0x10000")


def mapping_count_not_a_number(cfg):
    _set(cfg, "1600sub0", "DefaultValue", "three")


# Each broken copy and the message od.validate must report for it.
MESSAGES = {
    "map_72_bits": r"RPDO1 maps 72 bits, more than 64",
    "unmappable_mapped": r"TPDO1 entry 3 maps 0x2030:05, which is not PDO-mappable",
    "read_only_in_rpdo": r"RPDO1 entry 1 maps 0x6064:00 \(access ro\), which is not RPDO-mappable",
    "missing_1018_sub1": r"0x1018:01 is missing",
    "nodeid_suffix_form": r"0x1014:00 DefaultValue '0x80\+\$NODEID'.*write '\$NODEID\+0x\.\.\.'",
    "mapping_gap": r"RPDO1 entry 2 at 0x1600:02 is missing or has no valid value",
    "node_relative_mapping_count": r"RPDO1 entry 4 at 0x1600:04 is missing or has no valid value",
    "node_relative_mapping_entry": r"RPDO1 entry 2 maps 0x2020:01 with 17 bits, but the object has 16",
    "mapping_count_too_large": r"RPDO1 entry count 65536 at 0x1600:00 is more than 64",
    "mapping_count_not_a_number": r"RPDO1 has no valid entry count at 0x1600:00",
}


DEFECTS = {
    "map_72_bits": map_72_bits,
    "unmappable_mapped": unmappable_mapped,
    "read_only_in_rpdo": read_only_in_rpdo,
    "missing_1018_sub1": missing_1018_sub1,
    "nodeid_suffix_form": nodeid_suffix_form,
    "mapping_gap": mapping_gap,
    "node_relative_mapping_count": node_relative_mapping_count,
    "node_relative_mapping_entry": node_relative_mapping_entry,
    "mapping_count_too_large": mapping_count_too_large,
    "mapping_count_not_a_number": mapping_count_not_a_number,
}


def write_broken(name, directory):
    cfg = _read()
    DEFECTS[name](cfg)
    out = pathlib.Path(directory) / f"broken_{name}.eds"
    with out.open("w") as f:
        cfg.write(f)
    return out
