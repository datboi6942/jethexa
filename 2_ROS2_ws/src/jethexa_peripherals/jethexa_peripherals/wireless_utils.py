import subprocess


def split_to_dict(info):
    info_dict = {}
    for i in info:
        if ',' in i:
            j = i.split(',')
            j = split_to_dict(j)
            info_dict.update(j)
        else:
            j = i.split(' ')
            if len(j)>= 2:
                info_dict[j[0]] = ''.join(j[1:])
    return info_dict

def dev_info(ifname):
    try:
        cmd = ["iw", "dev", ifname, "info"]
        info = subprocess.check_output(cmd, stderr=subprocess.DEVNULL, timeout=5)
        info = str(info, encoding='utf8').replace('\t', '').replace(':', '').replace(', ', ',').split('\n')
        info = split_to_dict(info)
        return info
    except (subprocess.CalledProcessError, subprocess.TimeoutExpired, FileNotFoundError):
        return {}

def dev_link(ifname):
    try:
        cmd = ["iw", "dev", ifname, "link"]
        link = subprocess.check_output(cmd, stderr=subprocess.DEVNULL, timeout=5)
        link = str(link, encoding='utf8').replace('\t', '').replace(':', '').replace(', ', ',').split('\n')
        link = split_to_dict(link)
        return link
    except (subprocess.CalledProcessError, subprocess.TimeoutExpired, FileNotFoundError):
        return {}

def dev_state(ifname):
    state = {'mode':'None', 'ssid':'None'}
    info = dev_info(ifname)
    if not info or 'type' not in info:
        return state
    mode = 'STA' if info['type'] != 'AP' else 'AP'
    if mode == 'AP':
        if 'ssid' in info:
            state['ssid'] = info['ssid']
            state['mode'] = 'AP'
    else:
        link = dev_link(ifname)
        if 'SSID' in link:
            state['ssid'] = link['SSID']
            state['mode'] = 'STA'
    return state

if __name__ == '__main__':
    a = dev_state('wlan0')
    print(a)