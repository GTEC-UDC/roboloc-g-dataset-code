# import the necessary packages
import queue
from threading import Thread
import time

from queue import Queue

import av
from more_itertools import peekable
import numpy as np
from expiringdict import ExpiringDict


# Based on https://gist.github.com/Eugeny/5e1d496b5b01ea5be0d6ddb631d7702e
class AvVideoReader:
    def __init__(self, path, stream_number=0, max_seek_search=250, thread_type=None):
        self.container = av.container.open(path)
        av.container
        self.position = 0
        self.stream = self.container.streams.video[stream_number]
        if thread_type is not None:
            self.stream.thread_type = thread_type
        self.total_frames = self.stream.frames
        self.fps = float(self.stream.guessed_rate)
        self.max_seek_search = max_seek_search
        self.width = self.stream.codec_context.width
        self.height = self.stream.codec_context.height
        self.duration = float(self.stream.duration * self.stream.time_base)
        if not np.isclose(self.duration, self.total_frames / self.fps):
            # raise a warning
            print(f"AvVideoReader: Warning. The duration ({self.duration}) of the video "
                  f"does not match frames / fps  ({self.total_frames} / {self.fps})")

        self.seek(0)

    def __del__(self):
        self.container.close()

    def iter_frames(self):
        for frame in self.container.decode(self.stream):
            yield frame

    def close(self):
        self.container.close()

    def read(self):
        try:
            frame = next(self.iter)
        except StopIteration:
            self.end = True
            return None
        self.position += 1
        return frame.to_rgb().to_ndarray(format='bgr24')

    def seek(self, frame, advance_from_keyframe=True):
        pts = int(frame * self.stream.duration / self.stream.frames)
        self.container.seek(pts, stream=self.stream)
        self.iter = peekable(self.iter_frames())
        if not advance_from_keyframe:
            f = self.iter.peek(None)
            if f is None:
                self.end = True
                self.position = -1
            else:
                self.end = False
                self.position = int(f.pts / self.stream.duration * self.stream.frames)
        else:
            for j, f in enumerate(self.iter):
                if j > self.max_seek_search:
                    raise RuntimeError(f'Did not find target within {self.max_seek_search} frames of seek')
                if f.pts >= pts - 1:
                    self.end = False
                    self.position = frame
                    self.iter.prepend(f)
                    return
            self.end = True
            self.position = -1


class FileVideoReader:
    def __init__(self, path, transform=None, queue_size=16):
        # initialize the file video stream along with the boolean
        # used to indicate if the thread should be stopped or not
        self.stream = AvVideoReader(path, thread_type='AUTO')
        self.stopped = False
        self.transform = transform

        # initialize the queue used to store frames read from
        # the video file
        self.Q = Queue(maxsize=queue_size)
        # intialize thread
        self.thread = Thread(target=self.update, args=())
        self.thread.daemon = True

        self.frame_to_read_q = Queue()
        # Some useful stats
        self.total_video_frames = self.stream.total_frames
        self.video_fps = self.stream.fps
        self.video_width = self.stream.width
        self.video_height = self.stream.height
        self.video_duration = self.stream.duration

        self.frame_cache = ExpiringDict(max_len=queue_size, max_age_seconds=10)


    def start(self):
        # start a thread to read frames from the file video stream
        self.thread.start()
        return self

    def update(self):
        curr_frame = 0  # frame in video stream

        # keep looping infinitely
        while True:
            # if the thread indicator variable is set, stop the
            # thread
            if self.stopped:
                break

            # otherwise, ensure the queue has room in it
            if not self.Q.full():
                try:
                    frame_to_read = self.frame_to_read_q.get_nowait()
                except queue.Empty:
                    frame_to_read = curr_frame

                if frame_to_read != curr_frame:
                    #print(f'Seeking to frame {frame_to_read}')
                    self.stream.seek(frame_to_read, advance_from_keyframe=False)
                    curr_frame = self.stream.position
                    if curr_frame == -1:
                        curr_frame = frame_to_read

                # read the frame from the file
                frame = self.stream.read()

                if frame is not None:
                    # if there are transforms to be done, might as well
                    # do them on producer thread before handing back to
                    # consumer thread. ie. Usually the producer is so far
                    # ahead of consumer that we have time to spare.
                    #
                    # Python is not parallel but the transform operations
                    # are usually OpenCV native so release the GIL.
                    #
                    # Really just trying to avoid spinning up additional
                    # native threads and overheads of additional
                    # producer/consumer queues since this one was generally
                    # idle grabbing frames.
                    if self.transform:
                        frame = self.transform(frame)

                    #print(f'Storing frame {curr_frame}')
                    # add the frame to the queue
                    self.Q.put((frame, curr_frame))
                    curr_frame += 1
                else:
                    #print(f'Frame {curr_frame} not available')
                    self.Q.put((None, curr_frame))

                    if curr_frame >= self.total_video_frames - 1:
                        # Wait until other frame number is requested
                        with self.frame_to_read_q.not_empty:
                            while not self.frame_to_read_q._qsize() and not self.stopped:
                                self.frame_to_read_q.not_empty.wait(0.01)

            else:
                time.sleep(0.002)  # Rest for 2ms, we have a full queue

        self.stream.close()

    def read(self, frame_number):
        assert frame_number >= 0

        # Search in the cache
        frame = self.frame_cache.get(frame_number, default=None)
        if frame is not None:
            return frame
        # get next frame in the queue
        try:
            frame, curr_frame_num = self.Q.get(timeout=0.01)
            self.frame_cache[curr_frame_num] = frame
        except queue.Empty:
            curr_frame_num = -100000

        if frame_number == curr_frame_num:
            return frame
        if not curr_frame_num < frame_number <= curr_frame_num + self.Q.qsize():
            # Seek to the frame, i.e. request it
            self.frame_to_read_q.put(frame_number)
        # Discard frames until we obtain the requested frame
        while frame_number != curr_frame_num:
            frame, curr_frame_num = self.Q.get(timeout=1.0)
            self.frame_cache[curr_frame_num] = frame
        return frame

    # Insufficient to have consumer use while(more()) which does
    # not take into account if the producer has reached end of
    # file stream.
    def running(self):
        return not self.stopped

    def stop(self):
        # indicate that the thread should be stopped
        self.stopped = True
        # wait until stream resources are released (producer thread might be still grabbing frame)
        self.thread.join()
