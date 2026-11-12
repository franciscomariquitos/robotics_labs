import unittest
from unittest.mock import patch
from scripts.audit_qualified_queue import main


class QueueAuditCliTests(unittest.TestCase):
    def test_failed_audit_returns_failure_exit_status(self):
        with patch('scripts.audit_qualified_queue.audit',return_value={'passed':False}):
            self.assertEqual(main(['--trial','unused']),2)

    def test_passing_audit_returns_success_exit_status(self):
        with patch('scripts.audit_qualified_queue.audit',return_value={'passed':True}) as audit:
            self.assertEqual(main(['--trial','unused','--tcp-offset-mm','100','--tcp-cap','.25']),0)
            self.assertEqual(audit.call_args.args[2:],(100.,.25))
