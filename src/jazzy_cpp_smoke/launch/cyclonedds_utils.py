import os


def ensure_cyclonedds_udp_cap():
    """保留 ~/.bashrc 中已有的 CycloneDDS 单播配置，仅补充消息分片上限。

    WSL2 mirrored 模式下 127.0.0.1 会静默丢弃超过 1472B 的单包 UDP，
    CycloneDDS 默认 MaxMessageSize=14720B 会导致 /scan（约 1512B）在
    BEST_EFFORT 订阅端（AMCL、代价地图、RViz2、topic hz）完全丢包。
    """
    uri = os.environ.get('CYCLONEDDS_URI', '')
    if os.environ.get('RMW_IMPLEMENTATION') != 'rmw_cyclonedds_cpp':
        return None
    if '</General>' in uri:
        tags = ''
        if '<MaxMessageSize>' not in uri:
            tags += '<MaxMessageSize>1400B</MaxMessageSize>'
        if '<FragmentSize>' not in uri:
            tags += '<FragmentSize>1344B</FragmentSize>'
        if not tags:
            return None
        return uri.replace('</General>', tags + '</General>', 1)
    if not uri:
        return (
            '<CycloneDDS><Domain><General>'
            '<MaxMessageSize>1400B</MaxMessageSize>'
            '<FragmentSize>1344B</FragmentSize>'
            '</General></Domain></CycloneDDS>'
        )
    return None
