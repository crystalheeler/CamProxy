"""Key provisioning flow against host_api: plaintext -> zero-PSK Noise set key -> new key only."""
import asyncio, base64, os, sys
from aioesphomeapi import APIClient, ZERO_NOISE_PSK
from aioesphomeapi.core import InvalidEncryptionKeyAPIError, APIConnectionError
H, P = "127.0.0.1", 16053
async def info(psk):
    c = APIClient(H, P, None, noise_psk=psk, client_info="t")
    await c.connect(login=True)
    d = await c.device_info()
    return c, d
async def main():
    c, d = await info(None)
    print("plaintext ok; supported", d.api_encryption_supported, "provisionable", d.api_encryption_provisionable)
    await c.disconnect()
    c, d = await info(ZERO_NOISE_PSK)
    key = base64.b64encode(os.urandom(32)).decode()
    print("zero-psk noise ok; set key ->", await c.noise_encryption_set_key(key.encode()))
    await asyncio.sleep(0.5)
    try: await c.disconnect()
    except Exception: pass
    c, d = await info(key)
    print("new key ok; provisionable", d.api_encryption_provisionable)
    await c.disconnect()
    for label, psk in (("plaintext", None), ("zero", ZERO_NOISE_PSK)):
        try:
            c, d = await info(psk); print(label, "UNEXPECTEDLY accepted"); await c.disconnect()
        except Exception as e: print(label, "rejected:", type(e).__name__)
asyncio.run(main())
