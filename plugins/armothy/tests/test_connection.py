import unittest
from connection import validate_local_endpoint

class LocalEndpointTests(unittest.TestCase):
    def test_displayed_custom_port_is_supported(self):
        for host in ('127.0.0.1','localhost','[::1]'):
            url=f'http://{host}:52476/mcp'
            self.assertEqual(validate_local_endpoint(url),url)

    def test_nonlocal_and_ambiguous_endpoints_are_rejected(self):
        for url in ('https://example.com/mcp','http://192.168.1.2:123/mcp',
                    'http://127.0.0.1/mcp','http://127.0.0.1:123/other',
                    'http://user@127.0.0.1:123/mcp','http://127.0.0.1:123/mcp?key=value'):
            with self.subTest(url=url),self.assertRaises(ValueError):
                validate_local_endpoint(url)
