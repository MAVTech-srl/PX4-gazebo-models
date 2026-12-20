"""Generate a perception-only warehouse with physical contacts on the floor only."""
from pathlib import Path
import xml.etree.ElementTree as ET


def generate(source):
    doc = ET.parse(source)
    world = doc.find('world')
    if world.get('name') != 'warehouse_100':
        raise ValueError('Expected the original warehouse_100 world')
    world.set('name', 'warehouse_100_visual')
    world.insert(0, ET.Comment(' Perception only. All obstacles except the floor are passable. '))
    for model in world.findall('model'):
        if model.get('name') == 'ground_plane':
            continue
        for link in model.findall('link'):
            for collision in link.findall('collision'):
                link.remove(collision)
    if (len(world.findall('.//collision')) != 1 or
            world.find("model[@name='ground_plane']/link/collision/geometry/plane") is None):
        raise ValueError('Only the ground plane should have a collision shape')
    ET.indent(doc, space='  ')
    return doc


if __name__ == '__main__':
    worlds = Path(__file__).resolve().parents[1] / 'worlds'
    generate(worlds/'warehouse_100.sdf').write(
        worlds/'warehouse_100_visual.sdf', encoding='utf-8', xml_declaration=True)
