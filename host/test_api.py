"""Exercise the API server with aioesphomeapi (the library Home Assistant uses)."""
import asyncio
import sys

from aioesphomeapi import APIClient
from aioesphomeapi.model import BluetoothProxyFeature

HOST = sys.argv[1]
PORT = int(sys.argv[2])
PSK = sys.argv[3] if len(sys.argv) > 3 and sys.argv[3] else None
ADDR = int(sys.argv[4], 16) if len(sys.argv) > 4 else 0x020000000003
DO_CONNECT = len(sys.argv) <= 5 or sys.argv[5] != "noconnect"


async def main():
    cli = APIClient(HOST, PORT, None, noise_psk=PSK, client_info="camproxy-test")
    await cli.connect(login=True)
    print("api version", cli.api_version)
    info, entities, services = await cli.device_info_and_list_entities()
    print("device", info.name, info.mac_address, info.esphome_version, "bt", info.bluetooth_mac_address)
    flags = info.bluetooth_proxy_feature_flags_compat(cli.api_version)
    print("ble flags", BluetoothProxyFeature(flags))
    for e in entities:
        print("entity", type(e).__name__, e.object_id, e.name, hex(e.key))

    # camera
    got = asyncio.get_running_loop().create_future()

    def on_state(state):
        if type(state).__name__ == "CameraState" and not got.done():
            got.set_result(state)

    cli.subscribe_states(on_state)
    cli.request_single_image()
    st = await asyncio.wait_for(got, 10)
    print("camera image bytes", len(st.data), st.data[:2].hex(), st.data[-2:].hex())

    # advertisements
    advs = []

    def on_raw(resp):
        advs.extend(resp.advertisements)

    unsub = cli.subscribe_bluetooth_le_raw_advertisements(on_raw)
    await asyncio.sleep(3)
    seen = {}
    for a in advs:
        seen.setdefault(a.address, []).append(a.rssi)
    print("advertisements", len(advs), "devices", len(seen))
    for addr, r in sorted(seen.items(), key=lambda kv: -max(kv[1]))[:12]:
        print(f"  {addr:012X} n={len(r)} rssi_max={max(r)}")

    free = []
    cli.subscribe_bluetooth_connections_free(lambda f, l, a: free.append((f, l, list(a))))
    await asyncio.sleep(0.5)
    print("connections free", free[-1] if free else None)

    if DO_CONNECT:
        connected = asyncio.get_running_loop().create_future()

        def on_conn(c, mtu, err):
            print("conn state", c, mtu, err)
            if not connected.done():
                connected.set_result((c, mtu, err))

        cancel = await cli.bluetooth_device_connect(
            ADDR, on_conn, timeout=30, feature_flags=flags, has_cache=False, address_type=1
        )
        res = await asyncio.wait_for(connected, 35)
        if res[0]:
            svcs = await cli.bluetooth_gatt_get_services(ADDR)
            for s in svcs.services:
                print(" svc", s.uuid, s.handle)
                for ch in s.characteristics:
                    print("   ch", ch.uuid, ch.handle, ch.properties, [d.uuid for d in ch.descriptors])
            await cli.bluetooth_device_disconnect(ADDR)
        cancel()
        await asyncio.sleep(1)
    unsub()
    await cli.disconnect()
    print("OK")


asyncio.run(main())
