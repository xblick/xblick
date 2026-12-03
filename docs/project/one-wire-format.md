# xblick 0.6: one wire format (ROS 2 Lyrical on Zenoh)

Status: approved by David on 2026-11-29. Sections 1 to 11 are the approved text. Section 12 lists what the code and
[the wire specification of 0.6](one-wire-format-spec.md) changed after the approval. The specification states the
exact, testable format.

## 1. Goal

- xblick uses the wire format of `rmw_zenoh` in ROS 2 Lyrical as its only format.
- A second publication on other keys does not exist. There is one code path.
- xblick does not depend on a ROS installation. All of the format is implemented in our code.
- No feature of 0.5 is lost.
- Topics, publishers and subscribers can be created and removed at run time.

Not in 0.6: ROS 2 Jazzy, ROS on DDS, a ROS package of ours. A bridge or a package can follow later.

## 2. What a program is on the wire

| Part | Format in 0.6 |
| --- | --- |
| Program | One ROS node, announced with a liveliness token. |
| Topic key | `<domain>/<topic>/<type name>/RIHS01_<type hash>` |
| Topic names | As `image_transport` has them: `<base>/image_raw`, `<base>/image_raw/compressed`, `<base>/camera_info`. |
| Payload | CDR, as today. |
| Attachment | ROS's 33 bytes (sequence number per publisher, time, gid), then our JSON object with the frame number, the source and the publish time. |
| Publisher, subscriber, service | One liveliness token each, with type, hash and QoS. |
| Parameters | The six `rcl_interfaces` services of the node. |
| Transforms, clock, diagnostics | ROS's global `/tf`, `/tf_static`, `/clock` and `/diagnostics`. |
| Domain | `ROS_DOMAIN_ID`, else 0. `--ros-domain` sets it. |

`--no-ros`, `--ros` and `XBLICK_ROS` are removed.

## 3. Our additions to ROS

A ROS node ignores these parts or does not see them.

| Addition | Where |
| --- | --- |
| Frame number, source, publish time | After the 33 bytes of the attachment. Stock Lyrical subscribers accept this (probe of 2026-11-29). |
| Program record (name, version, PC) and stream kind | One token and one record of ours per program, as today. |
| Rings in host and GPU memory | Two shared addresses below the image topic (section 5). |
| Types that ROS does not have (clouds on a ray table, `xblick_msgs`) | Keys in the same format, with our type names and our hashes. A later package `xblick_msgs` makes them readable for ROS nodes with no wire change. |
| RVL depth | Moves to image_transport's `compressedDepth`, if the bytes per frame are not larger. To be measured. |
| JSON keys (status, control of playback) | Our keys, as today. They have no message type. |

## 4. Addresses of images, compressed images and point clouds

Lyrical calls a type with a byte array a buffer type. Such a topic has more than one address. `K` is the topic's key.

```
K                         the topic's own key. Our publishers never send here.
K/_buf_cpu                bytes, for all byte readers together
K/_buf_xblick_shm         ring note, for all of our host ring readers together
K/_buf_xblick_cuda        ring note, for all of our GPU ring readers together
K/_buf/<id of a reader>   private: for one stock ROS reader with a backend plugin
                            (NVIDIA's CUDA backend now, a plugin of ours later)
```

Rules for a publisher of ours:

- It sends on an address only while a subscriber exists there. Zenoh reports that.
- It never sends on `K`. A stock reader listens on `K` and on one more address, and it must not get a frame twice.
- It sends on a private address only to a reader whose token asks for a backend (`cuda`, later `xblick`).
- Its token says `backends:cpu:;xblick:<PC id>`, so that our readers know that it offers rings.

Rules for a reader of ours:

- It selects one form before it subscribes, as `auto` does today:
  same PC and GPU reader: the GPU ring; same PC: the host ring; other PC: compressed or raw bytes;
  publisher is a stock ROS node: bytes, or NVIDIA's note on the same GPU.
- For bytes it listens on `K/_buf_cpu` and on `K`. A stock Lyrical publisher can use `K` at its start.
- Its token says `backends:cpu:`, so that a stock publisher sends it bytes on the shared address.

What other participants get:

| Participant | Result |
| --- | --- |
| Stock ROS byte reader | Bytes on `K/_buf_cpu`. |
| Isaac ROS node on the same GPU | NVIDIA's note on its private address. |
| Stock ROS node with no plugin of ours | Never a ring note. |
| Plain Zenoh tool with no token | It listens on `K/_buf_cpu` to get the bytes from our publishers. On `K` it gets nothing. |
| Jazzy reader | No images or clouds. Other types work. |

Nothing can be sent on `K` as a hint. Each stock reader decodes a sample on `K` as a full message.

Not tested yet, and necessary before this part starts:

- a ROS publisher that has a GPU plugin installed and sees `xblick` in a token;
- a ROS reader that restricts the backends that it accepts;
- what a stock Lyrical publisher sends when no subscriber token exists.

## 5. Rings

- A ring note is small. It names the ring, the PC and the GPU. All ring readers of a PC share one note per frame.
- The reader decides what to do with the note: read on the same GPU, copy from another GPU, or use bytes.
- Rings exist for raw images and point clouds. Compressed images go as bytes.
- Later, a ROS node with a plugin of ours announces `xblick` and gets the note on its private address. Its code does
  not change. This needs a ROS package of ours and is not part of 0.6.

## 6. A different type hash

A reader subscribes with a wildcard in place of the hash, so it sees every publisher of the topic and type.

- Equal hash: normal.
- Different hash: one warning line with both hashes, and the reader decodes the data. A decoding error stops the
  reader with a clear line.
- An option makes a different hash stop the reader at once.
- Command and control topics always stop at a different hash.

A stock ROS subscriber gets no data from a publisher with a different hash, and no message. We cannot change that.

Rule for our own message types: add new fields only at the end of the outermost message.

## 7. QoS

- Defaults by kind of data, with no setting necessary:
  images, clouds, detections: newest value, queue of 1, drop when the network is full;
  `/tf_static`: transient local; services: reliable.
- Two settings for a user: the queue depth of a reader, and "reliable" for a topic.
- A camera never waits for a slow reader.
- Each endpoint announces its true settings.
- More of ROS's QoS set can follow later.

## 8. Topics at run time

- A program can declare and remove publishers, subscribers and services at any time. Each is one token.
- If a program stops or loses its connection, its tokens disappear. A temporary graph leaves nothing behind.
- A generated name must be a ROS name: letters, digits and `_`, and no part starts with a digit. A helper function
  makes such names (for example `/track/t_3f9a/mask`).
- One node per program stays. A program adds temporary topics to its node.
- No file lists the topics. Type hashes are computed from the type.
- A test in the gate creates and removes many topics while a ROS tool and a reader of ours watch the graph.

## 9. Risks that stay

| Risk | Control |
| --- | --- |
| Upstream changes the format with no notice. | Container tests against a stock Lyrical install in the release gate. |
| A wrong attachment makes ROS subscriber processes abort. | One function writes every attachment. A test sends each form to a stock subscriber. |
| ROS readers ignore extra attachment bytes, but upstream does not promise it. | The same test. |
| The two shared ring addresses are our addition in upstream's `_buf` area. | Stock nodes never listen there. The names contain `xblick`. |
| Our Zenoh version must fit the one in Lyrical's `rmw_zenoh`. | Stay in Zenoh 1.x. |
| Many tokens per router. | Measure once with about 50 programs. |
| C++: a late ROS subscriber can get a `/tf_static` message twice. | Harmless. Fixed by a Zenoh C library with the advanced publisher. |

## 10. Change from 0.5

- 0.5 programs and 0.6 programs do not exchange data. All programs of a setup change together.
- `xblick play` maps recordings of 0.5 to the new keys.
- Node code that uses our API does not change, except for removed options and for names that are not ROS names.
- The relay and the bridge to a robot's software match keys. Their change is not examined yet.

## 11. Order of work (proposal)

1. The three missing tests (section 4) and the RVL comparison (section 3).
2. Keys, attachment and tokens as the only format in Python and C++; remove the old keys and `--no-ros`.
3. Buffer addresses and rings (sections 4 and 5).
4. Types without a ROS type on the new keys; the wildcard reader for type hashes.
5. Recordings of 0.5 in `xblick play`; relay and robot bridge.
6. Tests for topics at run time and for many tokens; docs.

## 12. Changed after approval

Each item names the approved text, what the specification states now, and why.

1. **Ring addresses carry the PC id.** Section 4 has one ring address of each kind for all ring readers. Now they are
   `K/_buf_xblick_shm/<PC id>` and `K/_buf_xblick_cuda/<PC id>` (spec 6.5, 6.6). A publisher puts on the addresses
   of its own PC, and a ring reader subscribes to those of its own PC. Without the PC id, a ring reader on another
   PC made a publisher write its rings, and a note of another PC could take the place of a note of the reader's PC.
2. **Own keys carry the domain.** Section 3 keeps our JSON keys "as today". Now every key of ours starts with
   `xblick/<domain>/` (spec 11.1), so that two setups on two ROS domains do not see each other's records.
3. **A command reader refuses a publisher of another hash.** Section 6 says that command topics stop at a different
   hash. Now a command reader refuses that publisher's samples with one line and takes those of the other publishers
   (spec 12.8). A stray publisher then cannot switch off a robot's command intake. Only a failed callback stops a
   command reader.
4. **Commands are ROS topics with a command object.** The design gives commands no format of their own. Now each
   sample of a command topic carries a command object after ROS's 33 bytes: the target session, a deadline on the
   reader's clock, a count, the sender's start and its session (spec 9.9, 9.10). The sender takes the reader's clock
   from the controller's status. The checks of 0.5 on a command need these fields, and ROS's attachment lacks them.
5. **Playback asks before it plays a command channel.** Section 10 maps recordings of 0.5 to the new keys. Now
   `xblick play` plays every channel of a recording or a rosbag2, and a channel that is not camera or sensor data
   only when the user confirms it (spec 15.1.2). A bag can hold any type of any program, and a replayed command
   could move a robot. A confirmed channel plays as `ros2 bag play` plays it, the recorded sample without a command
   object: stock ROS readers take it, and the command readers of 0.6 refuse it.
6. **Counts per publisher.** Section 7 names a setting "reliable". It keeps its name of 0.5, `blocking`, and a
   blocking publisher answers its count per publisher entity on `xblick/<domain>/<topic>/sent/<gid>` (spec 11,
   13.3). Several publishers share one topic, such as `/tf`, and a recorder checks each of them.
7. **A world's clock keeps its topic.** Section 2 puts the clock on ROS's global `/clock`. A world's clock is
   `/<world>/clock`, and `--ros-clock` also sends it on `/clock` (spec 9.6), because ROS has one `/clock` per
   domain. A controller's `<ctl>/tf` stays a topic of its own (spec 9.7), because its frames would clash with the
   robot's on `/tf`.
8. **No RVL size comparison.** Sections 3 and 11 ask for one. It does not take place (spec 10.6), because the RVL
   message of 0.5 already is the message of image_transport's `compressedDepth` plugin.
9. **The hold and refusals without a clock (2026-12-02).** Spec 9.10.3 as decided on 2026-11-29 gave the hold to a
   publisher when its command passed the checks on receipt. Now only a command that passes every check, those right
   before the effect among them, gives the hold (spec 9.10.3, 9.10.5). A command refused `late` or `age` held the
   reader before. Spec 9.10.7 took nothing from a status without a clock but `commands_stopped`. Now a sender also
   reads its own `refused/<gid>` there, and still takes no clock from it. Control's link leaves out the clock while
   another node's status is on the key, and its senders then learn the refusal `held` at once.
10. **The hold only for an accepted command, and a reply margin (2026-12-03, review 57).** Item 9 gave the hold
   to a command that passes every check of the reader. A command of a publisher whose token went before the hold
   took effect without holding the reader. Now it is refused `unknown_publisher` (spec 9.10.3). Control's link gave
   the hold before its controller's call, so a sender whose commands the controller rejected held the reader and
   never learned the rejection. Now the link gives the hold only to a command that the controller accepts, and
   refuses a rejected one with the case `rejected` in the sender's `refused/<gid>`. The bridge's controller manager
   checked only that the deadline had not passed, so a switch with less than its reply margin left was answered not
   ok although it took effect. Now it refuses such a command as expired (spec 9.9.2).
