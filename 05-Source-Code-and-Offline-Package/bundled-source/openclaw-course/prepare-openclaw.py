import json
from pathlib import Path
import secrets
import subprocess
import sys
from tempfile import NamedTemporaryFile


def configure_lan(config):
    # end0 是课程使用的 IQ8 板载网口。Bind to the course Ethernet interface.
    interfaces = json.loads(subprocess.check_output(
        ['ip', '-j', '-4', 'addr', 'show', 'dev', 'end0', 'scope', 'global']
    ))
    addresses = [addr['local'] for dev in interfaces for addr in dev['addr_info']]
    if len(addresses) != 1:
        raise SystemExit('OpenClaw needs one IPv4 address on end0. Check the Ethernet connection: ip -br -4 addr')

    gateway = config['gateway']
    port = gateway['port']
    address = addresses[0]
    lan_url = f'http://{address}:{port}'
    gateway.update(bind='custom', customBindHost=address)
    gateway.pop('tls', None)
    gateway.setdefault('controlUi', {})['allowedOrigins'] = [
        lan_url, f'http://127.0.0.1:{port}', f'http://localhost:{port}',
    ]
    return lan_url


def write_config(path, config):
    with NamedTemporaryFile(mode='w', encoding='utf-8', dir=path.parent, delete=False) as temp:
        temp.write(json.dumps(config, ensure_ascii=False, indent=2) + '\n')
    Path(temp.name).replace(path)


stage = Path(__file__).resolve().parent
state = stage / 'state'
path = state / 'openclaw.json'

if sys.argv[1:] == ['--lan']:
    # 更新网口地址时保留已有令牌。Keep the current token when updating the LAN address.
    config = json.loads(path.read_text(encoding='utf-8'))
    lan_url = configure_lan(config)
    write_config(path, config)
    print(f'OpenClaw LAN: {lan_url}/')
    sys.exit(0)

install_dir = Path(sys.argv[1])
ros_workspace = sys.argv[2]
config = json.loads((stage / 'openclaw.template.json').read_text(encoding='utf-8'))
lan_url = configure_lan(config)
config['gateway']['auth']['token'] = secrets.token_hex(32)
config['agents']['defaults']['workspace'] = str(install_dir / 'state/workspace')
config['plugins']['load']['paths'] = [str(install_dir / 'iq8-vision/index.mjs')]

entry = stage / 'iq8-vision/index.mjs'
source = entry.read_text(encoding='utf-8')
original = 'const workspace = "/home/arduino/openclaw-grap-jazzy";'
if source.count(original) != 1:
    raise SystemExit('Unexpected plugin workspace declaration')
entry.write_text(source.replace(original, f'const workspace = {json.dumps(ros_workspace)};'), encoding='utf-8')

state.mkdir(mode=0o700)
(state / 'workspace').mkdir()
write_config(path, config)
print(f'OpenClaw LAN: {lan_url}/')
