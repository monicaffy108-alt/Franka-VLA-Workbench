# Franka Robotiq End Effectors

Franka Desk lets you import custom end effector configurations including geometry, TCP, and inertia information.
Here are some configs for very common end effectors. See the [Franka End Effector Commissioning docs](https://download.franka.de/ride-cli-doc-v1.1.1/end_effector_commissioning.html) for more information about the file structure.
Masses were measured with a scale and inertias computed using OnShape with the manufacturer's CAD models.

| Preview                                                                                    | End Effector       | Package                                             |
|--------------------------------------------------------------------------------------------|--------------------|-----------------------------------------------------|
| <img src="img/robotiq-2f-85.png" alt="Robotiq 2F-85" width="220" />                        | `2F-85`            | [`robotiq-2f-85/`](robotiq-2f-85)                   |
| <img src="img/robotiq-2f-85-flipped.png" alt="Robotiq 2F-85 Flipped" width="220" />        | `2F-85 Flipped`    | [`robotiq-2f-85-flipped/`](robotiq-2f-85-flipped)   |
| <img src="img/robotiq-2f-85-zed-mini.png" alt="Robotiq 2F-85 with ZED Mini" width="220" /> | `2F-85 + ZED Mini` | [`robotiq-2f-85-zed-mini/`](robotiq-2f-85-zed-mini) |
| <img src="img/franka-hand.png" alt="Franka Hand" width="220" />                            | `Franka Hand`      | <Built-in>                                          |


## Usage

To "build" into an uploadable archive:

    tar -czf robotiq-2f-85.gz -C robotiq-2f-85 .
    tar -czf robotiq-2f-85-flipped.tar.gz -C robotiq-2f-85-flipped .
    tar -czf robotiq-2f-85-zed-mini.tar.gz -C robotiq-2f-85-zed-mini .

Then upload in Settings > End Effectors > Install
