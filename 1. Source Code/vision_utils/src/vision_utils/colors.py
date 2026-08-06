from jethexa_sdk.colors import colors as _colors, colors_bgr as _colors_bgr

rgb = {k.lower(): v for k, v in _colors.items() if k in ('RED', 'GREEN', 'BLUE', 'WHITE', 'BLACK')}

bgr = {k.lower(): v for k, v in _colors_bgr.items() if k in ('RED', 'GREEN', 'BLUE', 'WHITE', 'BLACK')}
