from pathlib import Path
import json
import unittest
import tempfile
import base64
from email import policy
from email.parser import BytesParser
from unittest.mock import patch
from openpilot.system.mapweb import shadow_gmail as M


class TestMail(unittest.TestCase):
  def setUp(self):
    tmp = tempfile.TemporaryDirectory()
    self.addCleanup(tmp.cleanup)
    self.home = Path(tmp.name)
    self.account = dict(to="test@example.org", scopes=[M.SCOPE], client_id="demo", client_secret="dummy", refresh_token="demo-token")
    self.job = self.home/"route.queue"
    self.job.write_bytes(M.message(self.account["to"],"test",None))

  def test_scope_and_permissions(self):
    f = self.home/"account.json"
    f.write_text(json.dumps(self.account))
    f.chmod(0o644)
    with self.assertRaises(PermissionError):
      M.config(self.home)
    f.chmod(0o600)
    self.assertEqual(self.account,M.config(self.home))
    f.write_text(json.dumps(dict(self.account,scopes=["other"])))
    with self.assertRaises(ValueError):
      M.config(self.home)

  def test_isolation(self):
    with patch.object(M,"post",side_effect=AssertionError):
      self.assertEqual(M.deliver(self.job,self.account,lambda: False, M.post),"已暫停")
      self.assertTrue(self.job.exists())

  def test_lost_response(self):
    def fake(url, body, headers):
      if url == M.TOKEN:
        return {"access_token":"test"}
      raise TimeoutError()
    with self.assertRaises(TimeoutError):
      M.deliver(self.job,self.account,lambda:True,fake)
    self.assertTrue(self.job.with_suffix(".uncertain").exists())
    self.assertFalse(self.job.exists())

  def test_network_down(self):
    def offline(*args):
      raise TimeoutError()
    with self.assertRaises(TimeoutError):
      M.deliver(self.job,self.account,lambda:True,offline)
    self.assertTrue(self.job.exists())

  def test_delivery(self):
    def fake(url, body, headers):
      if url == M.TOKEN:
        return {"access_token":"test"}
      self.assertEqual(url,M.SEND)
      self.assertEqual(headers["Authorization"],"Bearer test")
      return {"id":"mock"}
    self.assertEqual(M.deliver(self.job,self.account,lambda:True,fake),"已寄出")
    self.assertFalse(self.job.exists())

  def test_report(self):
    stored = dict(summary="警示 <img> --18", daily="統計",events=[])
    mail = BytesParser(policy=policy.default).parsebytes(base64.urlsafe_b64decode(json.loads(M.message("test@example.org","ABC",stored))["raw"]))
    self.assertEqual(mail["To"],"test@example.org")
    page,data = mail.iter_attachments()
    self.assertIn(b"&lt;img&gt;",page.get_payload(decode=True))
    self.assertEqual(stored,json.loads(data.get_payload(decode=True)))

  def test_filter(self):
    for name in ["one--18","two--18"]:
      (self.home/name).mkdir()
    items=M.scan(self.home,route_filter="one")
    self.assertEqual(list(items[1]),["one--18"])
    self.assertEqual(M.prepare(self.home,self.home,self.home,"one",self.account,lambda:True,True),"沒有偵測到音效，略過")
