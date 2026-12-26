"""Blocking video receivers. Run only on a worker, never on Qt's GUI thread."""
import os
import selectors
import subprocess

from gui_config import GUI

WIDTH, HEIGHT = 320, 240
FRAME_BYTES = WIDTH * HEIGHT * 3
JITTER_MS = GUI.video_jitter_ms
NTP_EPOCH = 2_208_988_800  # seconds between 1900 and 1970


class SenderClock:
    """One RTSP connection. Only the host reader can identify a legacy server."""
    def __init__(self):
        self.version = ''
        self.correction = 0.

    def manager_ready(self, source, manager):
        manager.connect('new-jitterbuffer', self.jitterbuffer_ready)

    def jitterbuffer_ready(self, manager, jitterbuffer, index, ssrc):
        self.correction = 0.
        session = manager.emit('get-internal-session', index)
        session.connect('on-receiving-rtcp', self.report, ssrc)

    def report(self, session, buffer, ssrc):
        # The first packet in a compound sender report starts with a 28-byte
        # header. Ignore receiver reports and unrelated synchronisation sources.
        if buffer.get_size() < 28:
            return
        header = buffer.extract_dup(0, 16)
        if header[0] >> 6 != 2 or header[1] != 200 or int.from_bytes(header[4:8], 'big') != ssrc:
            return
        # MediaMTX v1.9.3 bundles gortsplib v4.11.1. Its ntpTimeGoToRTCP
        # writes decimal nanoseconds instead of a binary fraction. Correct the
        # report's anchor, never the extrapolated per-frame fractional part.
        fraction = int.from_bytes(header[12:16], 'big')
        self.correction = fraction / 1e9 - fraction / 2**32 if fraction < 1_000_000_000 else 0.

    def unix_time(self, timestamp_ns):
        stamp = timestamp_ns / 1e9 - NTP_EPOCH
        return stamp + self.correction if self.version == 'v1.9.3' else stamp


def gstreamer():
    """Allow the existing FFmpeg-only installation and offline simulator."""
    try:
        import gi
        gi.require_version('Gst', '1.0')
        from gi.repository import Gst
        Gst.init(None)
    except (ImportError, ValueError):
        return None
    plugins = ('rtspsrc', 'rtph264depay', 'avdec_h264', 'videoconvert', 'videoscale', 'appsink')
    if Gst.version()[:2] >= (1, 22) and all(Gst.ElementFactory.find(p) for p in plugins):
        return Gst
    return None


def gst_pipeline(url, transport):
    # Decode complete access units before dropping frames. Keep the sink
    # independent of the presentation clock and bounded even if Python stalls.
    # TCP delivers in order. Dropping a compressed packet from a late burst
    # can invalidate the entire interval until the next keyframe.
    drop = 'true' if transport == 'udp' else 'false'
    return (
        f'rtspsrc name=stream location={url} protocols={transport} latency={JITTER_MS} '
        f'drop-on-latency={drop} do-retransmission=false add-reference-timestamp-meta=true '
        'tcp-timeout=5000000 ! application/x-rtp,media=video,encoding-name=H264 ! '
        'rtph264depay wait-for-keyframe=true request-keyframe=true ! '
        'video/x-h264,alignment=au ! avdec_h264 max-threads=1 discard-corrupted-frames=true ! '
        'videoconvert ! videoscale ! '
        f'video/x-raw,format=RGB,width={WIDTH},height={HEIGHT},pixel-aspect-ratio=1/1 ! '
        'appsink name=frames max-buffers=1 drop=true sync=false enable-last-sample=false'
    )


def gst_frames(stop, gst, description, clock):
    pipeline = gst.parse_launch(description)
    source = pipeline.get_by_name('stream')
    if source is not None:
        source.connect('new-manager', clock.manager_ready)
    sink = pipeline.get_by_name('frames')
    bus = pipeline.get_bus()
    reference = gst.Caps.from_string('timestamp/x-ntp')
    try:
        pipeline.set_state(gst.State.PLAYING)
        while not stop.is_set():
            sample = sink.emit('try-pull-sample', 50 * gst.MSECOND)
            # Drain bus notifications even on a continuous stream.
            message = bus.pop_filtered(gst.MessageType.ERROR | gst.MessageType.EOS)
            if message and message.type == gst.MessageType.ERROR:
                raise RuntimeError(message.parse_error()[0].message)
            if sample is None:
                if message:
                    return
                continue
            buf = sample.get_buffer()
            if buf.get_size() != FRAME_BYTES:
                raise RuntimeError('Unexpected camera frame size.')
            # RTCP sender reports map RTP time to NTP. This metadata may
            # be absent until the first report, or for the entire session.
            meta = buf.get_reference_timestamp_meta(reference)
            stamp = None
            if meta and meta.timestamp != gst.CLOCK_TIME_NONE:
                stamp = clock.unix_time(meta.timestamp)
            yield buf.extract_dup(0, FRAME_BYTES), stamp
            if message:  # EOS after the final sample
                return
    finally:
        pipeline.set_state(gst.State.NULL)


def ffmpeg_args(url, transport):
    # FFmpeg scopes thread counts to the next file. Auto frame threading
    # added ~19 frames on the operator laptop. Keep the first keyframe.
    size = f'{WIDTH}:{HEIGHT}'
    reorder = ['-max_delay', str(JITTER_MS * 1000), '-reorder_queue_size', '32']
    return [
        '-nostdin', '-hide_banner', '-loglevel', 'error',
        '-rtsp_transport', transport, *(reorder if transport == 'udp' else []),
        '-threads:v', '1', '-flags:v', '+low_delay',
        '-analyzeduration', '100000', '-probesize', '32768',
        '-i', url, '-map', '0:v:0', '-an',
        '-vf', f'scale={size}:force_original_aspect_ratio=decrease,pad={size}:(ow-iw)/2:(oh-ih)/2',
        '-pix_fmt', 'rgb24', '-threads:v', '1', '-fps_mode', 'passthrough',
        '-flush_packets', '1', '-f', 'rawvideo', 'pipe:1',
    ]


def ffmpeg_frames(stop, command):
    """Drain both pipes even during GUI stalls. RGB carries no source timestamp."""
    with subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                          stderr=subprocess.PIPE) as proc, selectors.DefaultSelector() as pipes:
        try:
            pipes.register(proc.stdout, selectors.EVENT_READ)
            pipes.register(proc.stderr, selectors.EVENT_READ)
            pending = bytearray()
            errors = b''
            while not stop.is_set() and pipes.get_map():
                for key, _ in pipes.select(.05):
                    chunk = os.read(key.fd, FRAME_BYTES)
                    if not chunk:
                        pipes.unregister(key.fileobj)
                    elif key.fileobj is proc.stderr:
                        errors = (errors + chunk)[-500:]
                    else:
                        pending.extend(chunk)
                        if len(pending) >= FRAME_BYTES:
                            yield bytes(pending[:FRAME_BYTES]), None
                            del pending[:FRAME_BYTES]
            if errors and not stop.is_set():
                raise RuntimeError(errors.decode(errors='replace').strip())
        finally:
            if proc.poll() is None:
                proc.kill()
