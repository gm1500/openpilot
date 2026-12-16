import io
import multiprocessing
import os
import struct
import queue
import threading
from types import SimpleNamespace
from unittest.mock import patch

import pytest
import requests
import zstandard

from openpilot.common import upload_priority as priority
from openpilot.common.utils import get_upload_stream


@pytest.fixture(autouse=True)
def priority_path(tmp_path, monkeypatch):
  monkeypatch.setattr(priority.Paths, 'shm_path', lambda: str(tmp_path))


def _hold_priority(directory, ready):
  with patch.object(priority.Paths, 'shm_path', return_value=directory), priority.map_download_priority():
    ready.send(True)
    ready.recv()


def test_process_exit_releases_pause_without_deleting_state(tmp_path):
  ctx = multiprocessing.get_context('spawn')
  parent, child = ctx.Pipe()
  process = ctx.Process(target=_hold_priority, args=(str(tmp_path), child))
  process.start()
  try:
    assert parent.poll(10), 'map worker did not acquire priority'
    assert parent.recv()
    assert priority.map_download_active()
    process.terminate()
    process.join(5)
    assert not process.is_alive()
    assert os.path.exists(priority._priority_path())
    assert not priority.map_download_active()
  finally:
    if process.is_alive():
      process.kill()
      process.join(5)
    parent.close()
    child.close()


def test_success_and_failure_release_pause():
  assert not priority.map_download_active()
  with priority.map_download_priority():
    assert priority.map_download_active()
  assert not priority.map_download_active()
  with pytest.raises(requests.ReadTimeout), priority.map_download_priority():
    assert priority.map_download_active()
    raise requests.ReadTimeout()
  assert not priority.map_download_active()


def test_hung_request_expiry(monkeypatch):
  clock = [100.]
  monkeypatch.setattr(priority.time, 'monotonic', lambda: clock[0])
  with priority.map_download_priority():
    clock[0] += priority.MAP_PRIORITY_TIMEOUT - .1
    assert priority.map_download_active()
    clock[0] += .2
    assert not priority.map_download_active()


def test_stale_or_invalid_state_cannot_pause_uploads():
  for raw in (b'', b'bad', struct.pack('d', float('inf')), struct.pack('d', float('nan'))):
    with open(priority._priority_path(), 'wb') as file:
      file.write(raw)
    assert not priority.map_download_active()


def test_coordination_error_does_not_block_maps_or_uploads(monkeypatch):
  monkeypatch.setattr(priority.Paths, 'shm_path', lambda: '/no/such/directory')
  with priority.map_download_priority():
    assert not priority.map_download_active()
  assert priority.MapAwareReader(io.BytesIO(b'payload')).read() == b'payload'


def test_active_upload_pauses_without_consuming_body_and_resumes(monkeypatch):
  payload = os.urandom(priority.UPLOAD_CHUNK_SIZE * 3 + 7)
  stream = io.BytesIO(payload)
  checks = []
  reader = priority.MapAwareReader(stream, lambda: checks.append(stream.tell()))
  received = reader.read(priority.UPLOAD_CHUNK_SIZE)
  lease = priority.map_download_priority()
  lease.__enter__()
  sleeps = []

  def sleep(seconds):
    sleeps.append(seconds)
    assert stream.tell() == priority.UPLOAD_CHUNK_SIZE
    if len(sleeps) == 3:
      lease.__exit__(None, None, None)

  monkeypatch.setattr(priority.time, 'sleep', sleep)
  try:
    while chunk := reader.read(1024 * 1024):
      assert len(chunk) <= priority.UPLOAD_CHUNK_SIZE
      received += chunk
  finally:
    lease.__exit__(None, None, None)
  assert len(sleeps) == 3
  assert checks[1:5] == [priority.UPLOAD_CHUNK_SIZE] * 4
  assert received == payload
  assert reader.tell() == len(payload)


def test_wait_keeps_cancellation_checks_responsive():
  def cancel():
    raise InterruptedError('cancelled')

  stream = io.BytesIO(b'payload')
  with priority.map_download_priority(), pytest.raises(InterruptedError):
    priority.MapAwareReader(stream, cancel).read()
  assert stream.tell() == 0


@pytest.mark.parametrize('compress', [False, True])
def test_http_content_length_and_body_are_preserved(tmp_path, compress):
  payload = os.urandom(priority.UPLOAD_CHUNK_SIZE * 3 + 7)
  file = tmp_path / 'upload'
  file.write_bytes(payload)
  stream, size = get_upload_stream(str(file), compress)
  with stream:
    request = requests.Request('PUT', 'https://example.invalid/upload', data=priority.MapAwareReader(stream)).prepare()
    assert int(request.headers['Content-Length']) == size
    assert 'Transfer-Encoding' not in request.headers
    received = b''.join(iter(lambda: request.body.read(65536), b''))
  assert len(received) == size
  assert (zstandard.ZstdDecompressor().decompress(received, max_output_size=len(payload)) if compress else received) == payload


@pytest.mark.parametrize('connect', [False, True])
def test_upload_entry_points_wait_before_requesting_urls_or_sending_body(tmp_path, monkeypatch, connect):
  from openpilot.system.athena import athenad
  from openpilot.system.loggerd import uploader

  file = tmp_path / 'qcamera.ts'
  payload = os.urandom(priority.UPLOAD_CHUNK_SIZE * 2 + 5)
  file.write_bytes(payload)
  lease = priority.map_download_priority()
  lease.__enter__()
  slept = []
  progress = []

  def sleep(seconds):
    slept.append(seconds)
    lease.__exit__(None, None, None)

  def put(url, *, data, headers, timeout):
    assert slept and not priority.map_download_active()
    assert isinstance(data, priority.MapAwareReader)
    request = requests.Request('PUT', url, data=data, headers=headers).prepare()
    assert int(request.headers['Content-Length']) == len(payload)
    assert b''.join(iter(lambda: data.read(65536), b'')) == payload
    return SimpleNamespace(status_code=200)

  def get(*args, **kwargs):
    assert slept and not priority.map_download_active()
    return SimpleNamespace(status_code=200, text='{"url":"https://example.invalid/upload","headers":{}}')

  monkeypatch.setattr(priority.time, 'sleep', sleep)
  monkeypatch.setattr(athenad.UPLOAD_SESS, 'put', put)
  monkeypatch.setattr(uploader.requests, 'put', put)
  monkeypatch.setattr(uploader, 'fake_upload', False)
  try:
    if connect:
      item = athenad.UploadItem(path=str(file), url='https://example.invalid/upload', headers={}, created_at=0, id='test')
      assert athenad._do_upload(item, lambda size, cur: progress.append((size, cur))).status_code == 200
      assert progress[-1] == (len(payload), len(payload))
    else:
      up = object.__new__(uploader.Uploader)
      up.dongle_id = 'test'
      up.api = SimpleNamespace(get=get, get_token=lambda: 'test')
      assert up.do_upload('qcamera.ts', str(file)).status_code == 200
  finally:
    lease.__exit__(None, None, None)


def test_connect_sentry_queue_preserves_priority_and_does_not_starve_driving_uploads(tmp_path, monkeypatch):
  from openpilot.system.athena import athenad

  sentry = tmp_path/'sentry'
  sentry.mkdir()
  (sentry/'.sentry').touch()
  monkeypatch.setattr(athenad, 'upload_queue', queue.PriorityQueue())
  monkeypatch.setattr(athenad, 'cancelled_uploads', set())
  items = [athenad.UploadItem(path=str(sentry/f'{i}.hevc'), url='unused', headers={}, created_at=123,
                             id=str(i), priority=i, retry_count=2) for i in range(8)]
  for item in items:
    athenad.upload_queue.put(item)
  regular = athenad.UploadItem(path=str(tmp_path/'qcamera.ts'), url='unused', headers={}, created_at=123, id='driving', priority=99)
  athenad.upload_queue.put(regular)
  assert athenad.next_upload_item(False) is regular
  with pytest.raises(queue.Empty):
    athenad.next_upload_item(False)
  # A held request can still be cancelled while onroad.
  athenad.cancelled_uploads.add('5')
  assert athenad.next_upload_item(False) is items[5]
  for i in (0, 1, 2, 3, 4, 6, 7):
    item = athenad.next_upload_item(True)
    assert item is items[i] and item.retry_count == 2 and item.created_at == 123


def test_connect_inflight_sentry_request_is_requeued_without_failed_attempt(tmp_path, monkeypatch):
  from openpilot.system.athena import athenad
  from openpilot.common.params import Params

  params = Params(str(tmp_path/'params'))
  params.put_bool('IsOffroad', True, block=True)
  monkeypatch.setattr(athenad, 'Params', lambda: params)
  monkeypatch.setattr(athenad, 'upload_queue', queue.PriorityQueue())
  monkeypatch.setattr(athenad, 'cur_upload_items', {})
  monkeypatch.setattr(athenad, 'RETRY_DELAY', 0)
  monkeypatch.setattr(athenad.UploadQueueCache, 'cache', lambda q: None)
  (tmp_path/'.sentry').touch()
  file = tmp_path/'fcamera.hevc'
  file.write_bytes(b'x' * 32768)
  item = athenad.UploadItem(path=str(file), url='https://example.invalid/upload', headers={}, created_at=123, id='event', retry_count=3)

  def put(url, *, data, **kwargs):
    assert len(data.read(16384)) == 16384
    params.put_bool('IsOffroad', False, block=True)
    data.read(16384)
    pytest.fail('Must defer when driving starts')

  monkeypatch.setattr(athenad.UPLOAD_SESS, 'put', put)
  with pytest.raises(priority.UploadDeferred):
    athenad._do_upload(item)
  athenad.cur_upload_items[0] = item
  athenad.retry_upload(0, threading.Event(), False)
  with pytest.raises(queue.Empty):
    athenad.next_upload_item(False)
  queued = athenad.next_upload_item(True)
  assert queued.id == item.id and queued.retry_count == 3 and queued.progress == 0


def test_connect_cache_keeps_held_sentry_and_inflight_upload_during_queue_handoff(tmp_path, monkeypatch):
  from contextlib import contextmanager
  from datetime import datetime

  from openpilot.common.params import Params
  from openpilot.system.athena import athenad

  params = Params(str(tmp_path/'params'))
  params.put_bool('IsOffroad', False, block=True)
  monkeypatch.setattr(athenad, 'Params', lambda: params)
  monkeypatch.setattr(athenad, 'upload_queue', queue.PriorityQueue())
  monkeypatch.setattr(athenad, 'cur_upload_items', {})
  monkeypatch.setattr(athenad, 'cancelled_uploads', set())
  monkeypatch.setattr(athenad.UploadQueueCache, 'lock', threading.Lock())
  monkeypatch.setattr(athenad, 'network_metered', lambda: False)

  class DeviceState(dict):
    def update(self, timeout):
      pass

  sm = DeviceState(deviceState=SimpleNamespace(networkType=SimpleNamespace(raw=1)))
  monkeypatch.setattr(athenad.messaging, 'SubMaster', lambda services: sm)
  sentry = tmp_path/'sentry'
  sentry.mkdir()
  (sentry/'.sentry').touch()
  created_at = int(datetime.now().timestamp() * 1000)
  held = athenad.UploadItem(path=str(sentry/'fcamera.hevc'), url='unused', headers={}, created_at=created_at,
                           id='held', priority=0)
  driving = athenad.UploadItem(path=str(tmp_path/'qlog.zst'), url='unused', headers={}, created_at=created_at,
                              id='driving', priority=99)
  athenad.upload_queue.put(held)
  athenad.upload_queue.put(driving)

  selected, publish_current = threading.Event(), threading.Event()
  cache_started, cached = threading.Event(), threading.Event()
  uploading, finish = threading.Event(), threading.Event()
  end_event = threading.Event()
  select_item = athenad.next_upload_item

  def select(offroad):
    item = select_item(offroad)
    selected.set()
    assert publish_current.wait(5)
    return item

  @contextmanager
  def upload(item, callback):
    uploading.set()
    assert finish.wait(5)
    yield SimpleNamespace(status_code=200)

  def snapshot():
    cache_started.set()
    athenad.UploadQueueCache.cache(athenad.upload_queue)
    cached.set()

  monkeypatch.setattr(athenad, 'next_upload_item', select)
  monkeypatch.setattr(athenad, '_do_upload', upload)
  worker = threading.Thread(target=athenad.upload_handler, args=(end_event,))
  cache_worker = threading.Thread(target=snapshot)
  worker.start()
  try:
    assert selected.wait(5)
    cache_worker.start()
    assert cache_started.wait(5)
    # A session restart must never snapshot the gap between removing eligible
    # work from the priority queue and publishing it as the active upload.
    assert not cached.wait(.05)
    publish_current.set()
    assert cached.wait(5) and uploading.wait(5)
    restored = params.get('AthenadUploadQueue')
    assert sorted(item['id'] for item in restored) == ['driving', 'held']
    assert all(not item['current'] and item['progress'] == 0 for item in restored)
    assert athenad.upload_queue.qsize() == 1
  finally:
    end_event.set()
    publish_current.set()
    finish.set()
    worker.join(5)
    if cache_worker.ident is not None:
      cache_worker.join(5)
  assert not worker.is_alive() and not cache_worker.is_alive()
