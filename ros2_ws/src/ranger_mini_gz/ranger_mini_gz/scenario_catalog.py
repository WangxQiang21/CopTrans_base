"""Maps available for new simulator runs."""

from ranger_mini_gz.transport_task import read_yaml


FACTORY_SCENE = "factory_indoor_01"
FACTORY_LAYOUT = "paper_cts"
TRANSPORT_MAPS = {
    FACTORY_SCENE: (FACTORY_LAYOUT, "工厂调度 · 障碍加密", 3),
    "f_v5_1_trunk_transport": ("default", "F-V5.1 · 叶片干线", 2),
    "v4_a_jacket_hard": ("default", "A · 导管架加障", 3),
    "v4_d_rocket_hard": ("default", "D · 航向挑战", 2),
    "v4_c_launcher_hard": ("default", "C · 四车收窄", 4),
}


def single_sites(directory):
    return {path.stem: path for path in sorted((directory / "single_history").glob("single_map*.yaml"))}


def manual_map_entries(directory, task, version):
    if task == "single":
        for name, path in single_sites(directory).items():
            yield name, read_yaml(path).get("label", name)
        return
    for name, (variant, label, count) in TRANSPORT_MAPS.items():
        if (count == 2) != (task == "double"):
            continue
        yield name if variant == "default" else f"{name}/{variant}", label


def active_layout(name, variant, task, directory):
    if task == "single":
        return variant == "default" and name in single_sites(directory)
    return name in TRANSPORT_MAPS and variant == TRANSPORT_MAPS[name][0]
