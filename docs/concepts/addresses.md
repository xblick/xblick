# Addresses

An image, a compressed image or a point cloud reaches its readers on more than one Zenoh key. This page explains
these keys, which we call the addresses of a topic, who listens on each of them, and why a publisher of ours never
sends on the topic's own key.

## The problem

A frame can travel in three ways: as bytes, as a note of a [host ring](rings.md) or as a note of a
[CUDA ring](gpu-frames.md). A stock ROS reader understands only the bytes. A ring reader of ours wants only the
note, because it reads the frame from memory on its own PC. Every reader must get each frame once, in the one form
that it reads.

ROS 2 Lyrical solves a part of this for message types with a byte array, such as `sensor_msgs/msg/Image`. Lyrical
calls such a type a buffer type. A topic of a buffer type has several keys below its own key, and each kind of reader
listens on one of them. Durchblick uses the same keys and adds two of its own.

## The addresses of a topic

`K` is the key of a topic, such as
`0/test/camera/color/image_raw/sensor_msgs::msg::dds_::Image_/RIHS01_d31d...`. Its addresses are:

| Address | Content | Who listens |
| --- | --- | --- |
| `K` | a full message | every stock ROS reader, and our byte readers |
| `K/_buf_cpu` | a full message, the same bytes as on `K` | stock ROS readers that take bytes, our byte readers, plain Zenoh tools |
| `K/_buf_xblick_shm/<PC id>` | a note of a frame in a host ring of that PC | our host ring readers on that PC |
| `K/_buf_xblick_cuda/<PC id>` | a note of a frame in a CUDA ring of that PC | our CUDA ring readers on that PC |
| `K/_buf/<gid>` | a full message, or NVIDIA's note of a CUDA buffer | one stock reader with a backend plugin, by its gid |

A reader announces with its liveliness token which of these it reads. The token's last part names the reader's
backends. A byte reader writes exactly `backends:cpu:`. A stock reader that accepts CUDA buffers writes
`backends:cuda:`. A publisher of ours writes `backends:cpu:;xblick:<PC id>`. The PC id tells our readers that the
publisher offers rings and on which PC they are.

The two ring addresses end in the same PC id, the boot id of the Linux kernel. A publisher puts its notes on the
addresses of its own PC, and a ring reader subscribes to the addresses of its own PC. So a publisher sees only the ring
readers on its PC, and it writes its rings only for them. A reader on another PC never makes it write a ring.

The diagram shows one frame of a publisher of ours and the readers that it reaches.

```
                       publisher of ours (camera on PC A)
                       token: backends:cpu:;xblick:<PC A>
                                       |
      +---------------+----------------+-----------------+------------------+
      |               |                |                 |                  |
      v               v                v                 v                  v
     K           K/_buf_cpu   K/_buf_xblick_shm/  K/_buf_xblick_cuda/  K/_buf/<gid>
  (nothing)        bytes            <PC A>             <PC A>          bytes, or
      :               |           ring note          ring note        NVIDIA's note
      :               |                |                 |                  |
  every stock     stock byte      host ring         CUDA ring         stock reader
  reader listens  readers,        readers of        readers of        with backends:cuda:
  here, and also  our byte        ours on PC A      ours on PC A      (an Isaac ROS node,
  on one address  readers,                                            for example)
  below           plain Zenoh
                  tools

  a ring reader on PC B subscribes to K/_buf_xblick_shm/<PC B>: nothing of PC A's camera comes there
```

## Who gets what

| Reader | It listens on | It gets |
| --- | --- | --- |
| a stock ROS reader that takes bytes, such as `ros2 topic echo` | `K` and `K/_buf_cpu` | the bytes on `K/_buf_cpu` |
| a stock ROS reader with a CUDA backend on the publisher's PC and GPU | `K` and `K/_buf/<its gid>` | NVIDIA's note on its private address ([GPU frames for ROS readers](../integrations/ros2.md#gpu-frames-for-ros-readers)) |
| a stock ROS reader with a CUDA backend elsewhere | `K` and `K/_buf/<its gid>` | the bytes on its private address |
| a byte reader of ours (`raw`, `compressed`, `compressed_depth`) | `K` and `K/_buf_cpu` | the bytes on `K/_buf_cpu` |
| a host ring reader of ours (`shm`) | `K/_buf_xblick_shm/<its PC id>` | the note of a publisher on its PC, and then the frame from the host ring |
| a CUDA ring reader of ours (`cuda`) | `K/_buf_xblick_cuda/<its PC id>` | the note of a publisher on its PC, and then the frame from the CUDA ring |
| a plain Zenoh subscriber without a token | the key that you give it | the bytes, if you give it `K/_buf_cpu` or `K/**` |
| a ROS 2 Jazzy reader, which has no backends part in its token | `K` | nothing |

A stock ROS reader never gets a ring note, because no stock reader listens on `_buf_xblick_shm` or
`_buf_xblick_cuda`. A ring note is small. It names the ring, the PC, the GPU and the slot of the frame. One note per
frame and per ring address serves every ring reader on the publisher's PC. A ring reader still compares the PC id in
the note with its own. A note that names another PC can only come from a publisher that puts it on the wrong address.
The reader drops such a note, counts it and writes one warning line.

Our byte readers also listen on `K`. A stock Lyrical publisher sends on `K` while it has not yet discovered every
reader that it counts. Our publishers never do.

## Why nothing goes on `K`

A stock reader listens on `K` and on one address below it. It decodes every sample on `K` as a full message. If a
publisher sent the bytes on `K` and on `K/_buf_cpu`, the reader would get each frame twice. A short hint on `K`, such
as "the frame is on `_buf_cpu`", does not work either, because the reader would decode the hint as a message and
fail. So a publisher of ours sends on the addresses only.

The price is one group of readers. A reader whose token has no backends part, such as a ROS 2 Jazzy reader, listens
on `K` alone. It gets no image, no compressed image and no cloud from our publishers. Other types, such as
`camera_info` or `/tf`, have no addresses and go on `K` as usual. A transient-local topic of a buffer type, such as
a cloud's rays, uses `K` only, as in `rmw_zenoh_cpp`.

## A publisher sends only on request

A publisher of ours sends on an address only while Zenoh's matching status says that a subscriber of that address
exists. Any Zenoh subscriber counts, also one on `K/**`. So the publisher encodes no JPEG while nobody reads
`compressed`, and it writes no ring while nobody reads its notes. A stock reader that takes bytes costs no ring
write, and a ring reader costs no bytes on the network. A subscriber of `K/**` matches every address of every PC,
so it makes the publisher send the bytes, write its rings and send their notes.

## What follows for you

- Read a topic with the API. A subscriber of ours selects the address by its transport ([Transports](transports.md)).
- A plain Zenoh tool that taps an image or a cloud of ours subscribes to `K/_buf_cpu`. A tap of `K` alone gets
  nothing. A tap of `K/**` gets the bytes and the ring notes, and it makes the publisher write its rings, also from
  another PC.
- A relay on PC B that offers a ring of a camera on PC A reads the stream as bytes and writes its own ring. Its notes
  go to `K/_buf_xblick_shm/<PC B>`, the address of the relay's PC.
- A plain Zenoh tool gets nothing from a stock Lyrical publisher of a buffer type. Such a publisher sends only to
  readers whose token it has seen.
- The addresses are part of the wire format of `rmw_zenoh_cpp`. The [wire specification](../project/one-wire-format-spec.md#6-buffer-types-and-their-addresses)
  states the rules exactly.

## Related pages

- [Transports](transports.md): how a reader selects its form.
- [Rings](rings.md) and [Frames on the GPU](gpu-frames.md): what a ring note points to.
- [Durchblick and ROS 2](../integrations/ros2.md): what ROS nodes receive.

## Status and limits

- A reader that restricts its backends to `cuda` reads only its private address and `K`. Our publisher sends it the
  bytes on the private address where NVIDIA's note does not apply.
- A ROS node with a plugin of ours, which would read our ring notes on its private address, does not exist yet.
