"""Create an isolated, all-virtual SDK workspace; never edit deployed XML."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import socket
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
DATA = Path(__file__).resolve().parent / 'data/model_action_sample'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def check_ports(config):
    root = ET.parse(config).getroot()
    endpoints = {(int(x.get(k)), socket.SOCK_DGRAM if x.get('connect_type') == 'UDP' else socket.SOCK_STREAM)
                 for x in root.iter() for k in ('port', 'file_socket_port') if x.get(k) and x.tag != 'CameraInfo'}
    held = []
    try:
        for port, kind in sorted(endpoints):
            s = socket.socket(socket.AF_INET, kind)
            held.append(s)
            if kind == socket.SOCK_STREAM:
                s.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
            s.bind(('0.0.0.0', port))
    except OSError as exc:
        raise RuntimeError(f'端口 {port} 检查失败 ({exc})；停止测试，不终止已有进程') from exc
    finally:
        for s in held:
            s.close()
    return sorted(p for p, _ in endpoints)


def validate(config):
    config=Path(config)
    for resource in ('program','doc','translate_resources','web','log'):
        if not (config.parent/resource).is_dir():
            raise ValueError(f'missing runtime resource: {resource}')
    r = ET.parse(config).getroot()
    slaves = [x for x in r.iter() if x.tag == 'EthercatSlave' or 'is_virtual' in x.attrib]
    if len(r.findall('.//EthercatSlave')) != 14 or any(x.get('is_virtual') != 'true' for x in slaves):
        raise ValueError('拒绝启动：所有 EtherCAT 和外设从站必须虚拟化')
    if r.find('.//EthercatMaster').get('sample_period_ns') != '4000000':
        raise ValueError('control period changed')
    motors = r.findall('.//MotorConfig')
    if [int(x.get('slave')) for x in motors] != list(range(2, 14)):
        raise ValueError('unexpected motor/slave mapping')
    return check_ports(config)


def prepare(dest, port_offset=0):
    if type(port_offset) is not int or not 0<=port_offset<=45000:
        raise ValueError('invalid virtual port offset')
    dest = Path(dest).resolve()
    if dest.exists():
        raise FileExistsError(f'refuse to overwrite runtime: {dest}')
    dest.mkdir(parents=True)
    tree = ET.parse(ROOT / 'kaanh.xml')
    r = tree.getroot()
    changes = []
    port_map = {}
    for x in r.iter():
        if x.tag == 'EthercatSlave' or 'is_virtual' in x.attrib:
            changes.append({'tag': x.tag, 'id': x.get('phy_id'), 'old': x.get('is_virtual'), 'new': 'true'})
            x.set('is_virtual', 'true')
        if x.tag != 'CameraInfo':
            for key in ('port','file_socket_port'):
                if x.get(key):
                    original=int(x.get(key));replacement=original+port_offset
                    if not 1<=replacement<=65535:raise ValueError('virtual port out of range')
                    port_map[str(original)]=replacement;x.set(key,str(replacement))
        if port_offset and x.tag=='ModbusTcpServer':x.set('ip','127.0.0.1')
        if port_offset and x.tag=='System':x.set('mount_dir',str(dest/'media'))
    pool = r.find('.//PlanPoolObject')
    # The native interface suite does not preload the timed plugin. Timed
    # sessions register their plans at init, keeping this clone usable for both.
    for child in list(pool):
        if child.tag.startswith('joint_tracking.'):
            pool.remove(child)
    plan = ET.SubElement(pool, 'kaanh.FollowerAj', {'name': 'plan'})
    cmd = ET.SubElement(plan, 'Command', {'__prop_name__': 'command', 'name': 'follower_aj_direct'})
    group = ET.SubElement(cmd, 'GroupParam', {'name': 'group_param'})
    for name, default in [('tg','1'),('continuous_id','-1'),('reinit','0')]:
        ET.SubElement(group, 'Param', {'name': name, 'default': default})
    tg_group = r.find(".//Command[@name='follower_aj_tg']/GroupParam")
    for name, default in [('tg','1'),('continuous_id','-1'),('reinit','0')]:
        ET.SubElement(tg_group, 'Param', {'name': name, 'default': default})
    tree.write(dest / 'kaanh.xml', encoding='utf-8', xml_declaration=True)
    ethercat = ET.parse(ROOT / 'ethercat.xml')
    for x in ethercat.getroot().iter():
        if x.tag == 'EthercatSlave' or 'is_virtual' in x.attrib:
            x.set('is_virtual', 'true')
    ethercat.write(dest / 'ethercat.xml', encoding='utf-8', xml_declaration=True)
    # Each runtime owns mutable programs, templates, translations and databases.
    shutil.copytree(ROOT / 'program', dest / 'program')
    for resource in ('doc', 'translate_resources'):
        shutil.copytree(ROOT / resource, dest / resource)
    (dest / 'media').mkdir()
    (dest / 'web').mkdir()
    (dest / 'log').mkdir()
    (dest / 'manifest.json').write_text(json.dumps({
        'baseline': '2c09160', 'sdk': '2.5.10.6', 'source_xml_sha256': sha(ROOT / 'kaanh.xml'),
        'virtual_xml_sha256': sha(dest / 'kaanh.xml'), 'changes': changes,
        'sample_period_ns': 4000000, 'gripper_io': False,
        'port_offset':port_offset,'port_map':port_map,
        'physical_mapping': {'left': {'ee_id': 1, 'motor_ids': list(range(6, 12))},
                             'right': {'ee_id': 0, 'motor_ids': list(range(6))}},
    }, ensure_ascii=False, indent=2) + '\n')
    return dest


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('directory', type=Path)
    p.add_argument('--check-only', action='store_true')
    a = p.parse_args()
    d = a.directory if a.check_only else prepare(a.directory)
    print(json.dumps({'directory': str(d), 'free_ports': validate(d / 'kaanh.xml')}, ensure_ascii=False))
