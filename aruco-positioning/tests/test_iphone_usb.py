from __future__ import annotations

import argparse
import io
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import cv2
import numpy as np

from webcam_bench.__main__ import main
from webcam_bench.usb import MultipartJPEG, stream_usb, usb_route


def jpeg():
    ok, data = cv2.imencode('.jpg', np.full((32, 48, 3), 150, np.uint8))
    assert ok
    return data.tobytes()


def part(payload=None, boundary=b'--dcmjpeg'):
    payload = jpeg() if payload is None else payload
    return (boundary+b'\r\nContent-Type: image/jpeg\r\nContent-Length: '+
            str(len(payload)).encode()+b'\r\n\r\n'+payload+b'\r\n')


class ShortReads(io.BytesIO):
    def read(self, count=-1):
        return super().read(min(count, 7) if count >= 0 else 7)


class USBMultipartTests(unittest.TestCase):
    def test_droidcam_boundary_and_fragmented_body(self):
        payload = jpeg()
        reader = MultipartJPEG(ShortReads(part(payload)), 'multipart/x-mixed-replace;boundary=--dcmjpeg')
        self.assertEqual(reader.frame(), payload)

    def test_standard_mime_boundary_and_consecutive_frames(self):
        payload = jpeg()
        body = part(payload, b'--camera')+part(payload, b'--camera')
        reader = MultipartJPEG(io.BytesIO(body), 'multipart/x-mixed-replace; boundary="camera"')
        self.assertEqual(reader.frame(), payload)
        self.assertEqual(reader.frame(), payload)

    def test_truncation_is_not_reported_as_frame(self):
        reader = MultipartJPEG(io.BytesIO(part()[:-20]), 'multipart/x-mixed-replace;boundary=--dcmjpeg')
        with self.assertRaises(EOFError):
            reader.frame()

    def test_invalid_content_length_and_duplicate_headers(self):
        body = part()
        bad = [body.replace(b'Content-Length: ', b'Content-Length: 999999999', 1),
               body.replace(b'Content-Type: image/jpeg', b'Content-Type: image/jpeg\r\nContent-Length: 2', 1),
               body.replace(b'Content-Length:', b'X-Length:', 1)]
        for value in bad:
            with self.assertRaises(ValueError):
                MultipartJPEG(io.BytesIO(value),'multipart/x-mixed-replace;boundary=--dcmjpeg').frame()

    def test_invalid_mime_or_jpeg_rejected(self):
        with self.assertRaises(ValueError):
            MultipartJPEG(io.BytesIO(b''), 'text/html')
        with self.assertRaises(ValueError):
            MultipartJPEG(io.BytesIO(part(b'not a jpeg')), 'multipart/x-mixed-replace;boundary=--dcmjpeg').frame()


class USBRouteTests(unittest.TestCase):
    def test_wifi_route_is_rejected(self):
        routes = [{'dev':'wlp0s20f3','prefsrc':'192.168.1.2'}]
        with patch('webcam_bench.usb.subprocess.check_output', return_value=json.dumps(routes)), \
                patch('webcam_bench.usb.Path.exists',return_value=False):
            with self.assertRaisesRegex(RuntimeError,'non-iPhone-USB'):
                usb_route('192.168.1.1')

    def test_indirect_route_is_rejected(self):
        routes = [{'dev':'enx-test','prefsrc':'172.20.10.4','gateway':'172.20.10.1'}]
        with patch('webcam_bench.usb.subprocess.check_output', return_value=json.dumps(routes)):
            with self.assertRaisesRegex(RuntimeError,'directly reachable'):
                usb_route('172.20.10.2')

    def test_public_or_loopback_host_is_rejected_without_query(self):
        with patch('webcam_bench.usb.subprocess.check_output') as command:
            for host in ['8.8.8.8','127.0.0.1']:
                with self.assertRaises(ValueError):
                    usb_route(host)
            command.assert_not_called()


class USBStreamingTests(unittest.TestCase):
    def options(self, output):
        return argparse.Namespace(output=output,host='172.20.10.1',port=4747,width=1920,height=1080,
                                  seconds=0.5,preview=False,rotate=0,track_marker=False,
                                  save_first_frame=False,save_frame_every=0,receive_mode='sequential')

    def test_http_failure_preserved_and_source_address_bound(self):
        with tempfile.TemporaryDirectory() as temp:
            output = Path(temp)/'failure'
            route = {'source_address':'172.20.10.4','interface':'enx-test','driver':'ipheth'}
            connection = Mock()
            connection.getresponse.return_value.status = 503
            with patch('webcam_bench.usb.usb_route',return_value=route), \
                    patch('webcam_bench.usb.http.client.HTTPConnection',return_value=connection) as constructor, \
                    patch('builtins.print'):
                self.assertEqual(stream_usb(self.options(output)),1)
            self.assertEqual(constructor.call_args.kwargs['source_address'],('172.20.10.4',0))
            report=json.loads((output/'summary.json').read_text())
            self.assertEqual(report['status'],'failed')
            self.assertEqual(report['frames'],0)
            self.assertFalse(report['flight_ready'])
            connection.close.assert_called_once()

    def test_complete_receive_records_actual_size_and_unknown_latency(self):
        with tempfile.TemporaryDirectory() as temp:
            output=Path(temp)/'receive'
            route={'source_address':'172.20.10.4','interface':'enx-test','driver':'ipheth'}
            response=io.BytesIO(part()*30)
            response.status=200
            response.getheader=lambda unused:'multipart/x-mixed-replace;boundary=--dcmjpeg'
            connection=Mock()
            connection.getresponse.return_value=response
            tick=[100.0]
            def clock():
                tick[0] += .03
                return tick[0]
            options=self.options(output)
            options.save_frame_every=.22
            options.rotate=90
            with patch('webcam_bench.usb.usb_route',return_value=route), \
                    patch('webcam_bench.usb.http.client.HTTPConnection',return_value=connection), \
                    patch('webcam_bench.usb.time.monotonic',side_effect=clock), patch('builtins.print'):
                self.assertEqual(stream_usb(options),0)
            report=json.loads((output/'summary.json').read_text())
            self.assertGreater(report['frames'],0)
            self.assertEqual(report['actual_decoded_dimensions'],[32,48])
            self.assertTrue(report['warnings'])
            self.assertIsNone(report['end_to_end_latency_ms'])
            self.assertIsNone(report['sensor_frame_drops'])
            self.assertEqual(report['unique_jpeg_payloads'],1)
            self.assertFalse(report['flight_ready'])
            rows=[json.loads(line) for line in (output/'frames.jsonl').read_text().splitlines()]
            saved=[row for row in rows if row['saved_frame']]
            self.assertGreaterEqual(len(saved),2)
            self.assertLess(len(saved),len(rows))
            self.assertEqual(report['periodic_frames_saved'],len(saved))
            self.assertEqual(saved[0]['stream_elapsed_s'],0)
            for previous,current in zip(saved,saved[1:]):
                self.assertGreaterEqual(current['stream_elapsed_s']-previous['stream_elapsed_s'],options.save_frame_every)
            for row in saved:
                self.assertEqual((output/row['saved_frame']).read_bytes(),jpeg())
                self.assertEqual(row['source_dimensions'],[48,32])

    def test_zero_capture_duration_keeps_recording_until_interrupted(self):
        with tempfile.TemporaryDirectory() as temp:
            output = Path(temp) / 'receive'
            route = {'source_address': '172.20.10.4', 'interface': 'enx-test', 'driver': 'ipheth'}
            response = Mock(status=200)
            response.getheader.return_value = 'multipart/x-mixed-replace;boundary=--dcmjpeg'
            connection = Mock()
            connection.getresponse.return_value = response
            clock = Mock(return_value=100.)
            frames = iter((100., 1001.))

            def next_frame():
                timestamp = next(frames, None)
                if timestamp is None:
                    raise KeyboardInterrupt
                clock.return_value = timestamp
                return jpeg()

            with patch('webcam_bench.usb.usb_route', return_value=route), \
                    patch('webcam_bench.usb.http.client.HTTPConnection', return_value=connection), \
                    patch.object(MultipartJPEG, 'frame', side_effect=next_frame), \
                    patch('webcam_bench.usb.time.monotonic', clock), patch('builtins.print'):
                code = main(['usb-stream', '--seconds', '0', '--receive-mode', 'sequential', '--output', str(output)])
                self.assertEqual(code, 130)
            report = json.loads((output / 'summary.json').read_text())
            self.assertEqual(report['status'], 'interrupted')
            self.assertEqual(report['frames'], 2)
            self.assertEqual(report['max_receive_gap_ms'], 901000.)


if __name__=='__main__':
    unittest.main()
