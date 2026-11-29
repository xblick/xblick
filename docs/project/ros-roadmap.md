# ROS 2: facts behind the wire format

[One wire format](one-wire-format.md) replaces the plan that this page once held, and the
[wire specification](one-wire-format-spec.md) fixes every byte. This page keeps the facts about `rmw_zenoh` that
the decision rests on and that the other pages do not repeat.

## A longer attachment

`rmw_zenoh` puts 33 bytes on every sample, request and reply: the sequence number, the source time and the gid of the
publisher. It reads its three fields with zenoh-ext's `Deserializer` and never checks that the bytes end there
(`AttachmentData(const zenoh::Bytes &)` in `attachment_helpers.cpp`). Our programs therefore put their JSON object
after the 33 bytes.

A probe published on a stock `listener`'s topic with modified attachments. The results were the same for Jazzy
(`rmw_zenoh_cpp` 0.2.13, 2026-11-17) and for Lyrical (`rmw_zenoh_cpp` 0.10.6, 2026-11-29), for rclcpp and rclpy
readers, and for an image reader on the topic's key and on `_buf_cpu`. Ten samples per case:

| Attachment | A stock reader |
| --- | --- |
| ROS's 33 bytes | heard 10, no log line |
| 33 bytes and 1 byte more | heard 10, no log line |
| 33 bytes and our JSON object (108 bytes) | heard 10, no log line |
| 33 bytes and 4096 bytes more | heard 10, no log line |
| none | heard 0, one error line per sample ("Unable to obtain attachment"), the process goes on |
| 32 bytes | heard 0, the process aborts (SIGABRT after "Failed to deserialize the payload") |
| our JSON object alone | heard 0, the process aborts in the same way |

The abort means that every program that writes on a ROS key must write at least ROS's 33 well-formed bytes. One
function per language writes every attachment of ours, and a test sends each form to a stock reader. That
`rmw_zenoh` ignores the extra bytes is a property of its code that it does not document.

## Which versions use these 33 bytes

ROS 2 requires metadata of each message, not a byte layout. An RMW fills `rmw_message_info_t` with the publisher's
gid, the sequence numbers and the source and reception times. How these travel is the RMW's own choice, and a DDS
RMW has no Zenoh attachment at all. The 33 bytes are `rmw_zenoh`'s format, and they are not a ROS 2 format.

| rmw_zenoh | ROS 2 | Attachment |
| --- | --- | --- |
| 0.1.0 | Humble | a name before each field: `"sequence_number"`, `"source_timestamp"`, `"source_gid"` |
| 0.1.12 (branch `humble`) | Humble | the 33 bytes |
| 0.2.0 to 0.2.3 | Jazzy | a name before each field, as 0.1.0 |
| 0.2.4 to 0.2.13 (branch `jazzy`) | Jazzy | the 33 bytes |
| 0.6.10 (branch `kilted`) | Kilted | the 33 bytes |
| 0.10.6 to 0.10.8 | Lyrical | the 33 bytes |

A subscriber of one layout that gets the other cannot deserialise it, and the failure aborts the subscriber process.
Humble's `rmw_zenoh` writes `TypeHashNotSupported` where a later key holds the type hash, so our keys never match a
Humble node. Jazzy's readers have no backends part in their tokens and read only a topic's own key, so they get no
image, compressed image or cloud from our publishers ([Addresses](../concepts/addresses.md#why-nothing-goes-on-k)).
`rmw_zenoh`'s tokens carry no version. The requirement is therefore stated as "`rmw_zenoh_cpp` 0.10.6 or newer on
Lyrical", and a container test against a stock Lyrical install checks it.

## Topic names

### Characters

ROS's rule for a full topic name (`rmw_validate_full_topic_name` in `rmw`):

- It starts with `/` and does not end with `/`.
- It has no `//`.
- It uses letters, digits, `_` and `/` only, and no part starts with a digit.
- It has at most 247 characters (`RMW_TOPIC_MAX_NAME_LENGTH`).

Our rule (`topics.check_name`, `ros.check_ros_name`) is the same, and a program refuses a longer name when it declares
the entity. Before a name gets to `rmw`, `rcl` also expands `~` (the node's name) and `{}` substitutions. A part
that starts with `_` makes the name hidden: `ros2 topic list` does not show it without `--include-hidden-topics`.
The design article [Topic and service names](https://design.ros2.org/articles/topic_and_service_names.html) also
asks for no repeated `_`, but `rcl` and `rmw` do not check it. The addresses below a key, such as `_buf_cpu`, are no
topic names.

### What a ROS name carries beyond the name

- The type: one name with two types is two ROS keys, and a stock subscriber sees only the one of its type and hash.
- The domain: the same name in two domains is two topics. Our own keys carry the domain too, below `xblick/<domain>/`.
- Names with a role in ROS: `/rosout`, `/parameter_events`, `/tf`, `/tf_static`, `/clock` and `/diagnostics`, and
  the parameter services below each node's name. Our programs use them with that role.
