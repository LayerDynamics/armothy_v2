import unittest
import jsonschema
from contracts import BY_NAME


class RootSelectorTests(unittest.TestCase):
    def test_inspection_requires_exactly_one_locator(self):
        schema = BY_NAME['fusion_inspect_entity']['inputSchema']
        for locator in ({'root_component': True}, {'entity_token': 'native-token'}):
            jsonschema.validate(dict(lineage='lineage', **locator), schema)
        for locator in ({}, {'root_component': False},
                        {'root_component': True, 'entity_token': 'native-token'}):
            with self.assertRaises(jsonschema.ValidationError):
                jsonschema.validate(dict(lineage='lineage', **locator), schema)

    def test_root_attributes_supported_but_root_rename_not_exposed(self):
        schema = BY_NAME['fusion_apply_changes']['inputSchema']
        args = dict(lineage='lineage', expected_state='state', operation_id='op')
        jsonschema.validate(dict(args, changes=[dict(kind='set_attribute',
            root_component=True, group='test', name='test', value='test')]), schema)
        with self.assertRaises(jsonschema.ValidationError):
            jsonschema.validate(dict(args, changes=[dict(kind='rename',
                root_component=True, name='changed')]), schema)
