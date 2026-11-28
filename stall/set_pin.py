"""Set the staff PIN for the stall web page.

    python3 -m stall.set_pin [--config PATH]

Asks twice (hidden input), accepts 4-6 digits, and stores only a bcrypt hash
in config.yaml (other keys are kept). The running supervisor picks it up on
the next PIN entry; no restart needed.
"""
import argparse
import getpass
import re
import sys

import bcrypt

from stall.web import CONFIG_PATH, load_config, save_config


def main(argv=None, config_path=None, getpass_fn=getpass.getpass, rounds: int = 12) -> int:
    ap = argparse.ArgumentParser(description='Set the staff PIN (4-6 digits).')
    ap.add_argument('--config', default=None, help=f'config file (default {CONFIG_PATH})')
    args = ap.parse_args([] if argv is None and config_path is not None else argv)
    path = config_path or args.config or CONFIG_PATH
    pin = getpass_fn('New staff PIN (4-6 digits): ')
    if not re.fullmatch(r'\d{4,6}', pin or ''):
        print('The PIN must be 4 to 6 digits. Nothing was changed.', file=sys.stderr)
        return 1
    if getpass_fn('Type the PIN again: ') != pin:
        print('The two PINs did not match. Nothing was changed.', file=sys.stderr)
        return 1
    cfg = load_config(path)
    cfg['pin_hash'] = bcrypt.hashpw(pin.encode(), bcrypt.gensalt(rounds=rounds)).decode()
    save_config(path, cfg)
    print(f'Staff PIN saved (hashed) in {path}.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
