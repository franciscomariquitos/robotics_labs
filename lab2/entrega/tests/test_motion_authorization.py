import unittest
from unittest.mock import Mock
from lite6lab.robot.continuous_swing import authorize_motion


class MotionAuthorizationTests(unittest.TestCase):
    def test_explicit_cli_authorization_does_not_prompt(self):
        journal=Mock();reader=Mock(side_effect=AssertionError('Must not prompt'))
        authorize_motion('TEST',journal,reader,confirm_motion=False)
        reader.assert_not_called()
        journal.write.assert_called_once_with('motion_authorized',robot_serial='TEST',authorization='explicit_cli_connect_execute')

    def test_other_callers_keep_interactive_default(self):
        journal=Mock();reader=Mock(return_value='MOVE TEST')
        authorize_motion('TEST',journal,reader)
        reader.assert_called_once()
        self.assertEqual(journal.write.call_args.kwargs['authorization'],'interactive_phrase')

    def test_declined_phrase_is_not_authorization(self):
        journal=Mock()
        with self.assertRaisesRegex(RuntimeError,'declined'):
            authorize_motion('TEST',journal,lambda prompt:'')
        journal.write.assert_not_called()
