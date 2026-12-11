# Lab checklist

Each answer unlocks a decision or a phase (named in brackets).

How answers get here:
1. At the lab, Daniel writes **all** answers into `~/ros2_ws_3/src/lab_private/lab_checklist_fill_in.txt`
   (outside the repo; explanations of each item in `lab_checklist_explained.txt` next to it).
2. Afterwards a session copies the **non-private** answers into this file, under each question.
   Private answers are entered here as "see private notes".

**This file is public (GitHub fork).** Never write IP addresses, network setup, logins (Desk),
anything showing a person, or ultrasound images here. **All photos stay in
`~/ros2_ws_3/src/lab_private/`**; only measurements taken from them are written here.

Answers copied 2026-11-28. `[x]` = answered, `[ ]` = still open (what is missing is named).
Source tags: **(lab)** seen in the lab, **(doc)** manufacturer document (see Sources at the end),
**(infer)** concluded, not seen.

## A. Robot (unlocks Phase 2 R0, Phase 5)

- [ ] Panda system version shown in Desk (needed: compatible with libfranka 0.9.2, i.e. 4.2.1 or newer, per the libfranka CHANGELOG):
  **4.2.0 (lab): too old for libfranka 0.9.2.** It will be upgraded to 4.2.2, probably by Daniel.
  Open: confirm 4.2.2 in Desk after the upgrade. Arm and Control both built November 2019 (lab).
- [ ] Robot IP address for the control interface, and the PC's network setup:
  see private notes. Open: the lab PC's address and network card.
- [x] Is the control interface (FCI) feature available and activated?
  Yes, the FCI licence is present and already in use (lab). Open detail: the exact activation steps in Desk.
- [x] Is this PC (realtime kernel) the one that will control the real robot?
  **No (lab).** A separate Ubuntu lab PC, connected to the Control box by Ethernet, controls the robot.
  Our workspace must be installed there. Open: its Ubuntu and ROS version, realtime kernel yes/no.
- [ ] Flange: hole pattern, hole size, centring diameter, locating pin (Panda datasheet, May 2018: DIN ISO 9409-1-A50, 50 mm bolt circle; measure to confirm the details):
  DIN ISO 9409-1-A50 (doc); 4 x M6 on a 50 mm circle (third-party source). The existing mount
  covers the flange, so the details are measured only if the mount is ever taken off.
- [x] Is the gripper mounted now, and may it be removed?
  No gripper: an existing mount holding the probe and the camera is on the flange (lab).
  Open: who may remove or refit the mount.
- [ ] Table: size, height of the surface relative to the robot base, where the phantom can stand:
  open (to be measured).
- [x] Where are the user stop and emergency stop, and what does each do?
  Both are on the table next to the robot's table (lab). Lab safety details are not recorded here.
- [-] Lab rules for working with the robot (alone or not, hours, sign-off):
  not recorded here (Daniel: not needed in the project documents).
- [ ] Who else uses ROS 2 on the lab network (need for a private `ROS_DOMAIN_ID`)?
  open.

## B. Probe (unlocks Phase 1 dimensions, Phase 5)

- [x] Probe manufacturer and model:
  Telemed MicrUs Pro-L40S (lab). The beamformer is inside the probe housing; one USB-C cable to a computer (doc).
- [ ] Type (linear, convex) and footprint of the transducer face (width, thickness, curvature):
  linear, 5 to 12 MHz, image width (field of view) 38.4 mm, flat face (doc).
  Open: physical width and thickness of the face (measure).
- [ ] Outer dimensions of the housing; photos from all sides with a ruler:
  111 x 76 x 30 mm without cable (doc). Open: which value is which axis, and the photos.
- [ ] Where may it be clamped? Any restrictions from its owner?
  It is already held by the existing mount (lab). Open: how it is clamped, owner restrictions.
- [ ] Mass of the probe (scale), and how the cable leaves it:
  228 g without cable (doc). Probe, camera and mount together about 1 kg (lab, estimate), so the
  mount itself is roughly 0.7 kg (infer). Open: weighing, cable direction.
- [ ] Is a 3D model of the probe available from the manufacturer or the lab?
  open.

Existing mount (lab): the probe is probably in line with the flange axis; the camera sits a little
up and away from the base and the probe, angled toward the work area. A TCP-to-flange matrix
exists in the lab and must be rechecked before use.

## C. 3D camera (unlocks D10, Phase 6)

- [x] Exact model (label on the camera):
  Intel RealSense D405 (lab). Passive stereo, no IR projector (doc).
- [x] Minimum and ideal working distance, field of view (datasheet):
  minimum 70 mm at 848x480, 100 mm at 1280x720; ideal 7 to 50 cm; depth field of view
  84 x 58 degrees at 1280x720 (doc).
- [ ] Connection (USB 3 needed?) and cable length to the PC along the arm:
  USB 3.1 Micro-B socket (lab, matches the datasheet); USB 3.1 Gen 1, USB 2 also works (doc).
  Open: cable length, whether an extension is needed.
- [x] Mounting holes on the camera:
  M3 holes (lab), 1/4-20 tripod thread (doc). The camera is already on the mount (lab).
- [x] Mass:
  58 g nominal, plus or minus 10 % (doc).
- [ ] Does its driver run on the lab PC? (Try: plug in, run the vendor viewer or the ROS driver.)
  open.
- [ ] Is a calibration board (checkerboard, ChArUco) available in the lab?
  open.

## D. Ultrasound system (unlocks D6, D11, D13, Phase 7)

The Telemed MicrUs Pro-L40S is a USB probe with the electronics inside: there is no separate machine.

- [x] Manufacturer and model of the machine:
  Telemed MicrUs Pro-L40S (lab); the probe is the whole system (doc).
- [x] Video outputs on the machine (HDMI, DVI, VGA, S-Video, none):
  none; images go over USB to a computer (doc).
- [ ] Is there a research interface, SDK or network streaming option? Which operating system does it need?
  Telemed offers an SDK for Windows and Android on request, with optional access to beamformed RF
  data (doc). Software runs on Windows 10/11 (Echo Wave II) or Android (Echo Wave A); no Linux
  driver found (doc). Open: does the lab have the SDK?
- [x] Is a frame grabber available in the lab? Model:
  not needed for this device (infer).
- [x] Is the machine or the frame grabber listed as supported by the PLUS toolkit?
  PLUS has a Telemed device (`TelemedVideo`), tested with MicrUs, Windows only, needs Telemed's
  drivers (doc). MicrUs Pro is not named explicitly.
- [ ] Has anyone in the lab already streamed images from it into Slicer or a PC? How?
  Yes (lab): a former student ran the Telemed software in a Windows 11 virtual machine on Ubuntu,
  and a small "frame sender" program sent the images over TCP/IP to Ubuntu. Chosen for now (D6).
  Open: the program and its source, how USB was passed to the VM, whether frames carry timestamps.
- [x] Can images or clips be saved on the machine and exported (format)?
  Yes: AVI, MP4, JPG, BMP, PNG, TIFF, DICOM, and Telemed's own formats (doc).
- [ ] Typical imaging depth for the phantom, and the pixel size at that depth if shown:
  device range 2 to 23 cm (doc). Open: depth used on the phantom, pixel size.
- [ ] Is there a foot switch or trigger input (useful for stop-and-go acquisition)?
  not found in the documents; open.
- [ ] Calibration phantoms or tools available (wire phantom, point target, water bath):
  open.

## E. Phantom and setup (unlocks Phases 5 to 9)

- [x] Abdomen phantom: manufacturer, model, size, what structures are inside:
  Sun Nuclear (CIRS) Triple Modality 3D Abdominal Phantom, Model 057A (lab). 26 x 19 x 12.5 cm,
  5 kg. Liver with six lesions, portal vein, two partial kidneys with one lesion each, partial
  lung, aorta, vena cava, spine, six ribs, in a muscle and fat layer; Zerdine gel (doc).
  Top surface: section of a cylinder, radius about 1 m (Daniel's estimate, 2026-12-11). The arch
  spans the 26 cm side; along the 19 cm side the top is straight (Daniel). Open: measured radius.
- [ ] Is ground truth available (datasheet dimensions, a CT or MR scan of the phantom)?
  open: the datasheet shows CT and MR images but does not say that data is supplied.
- [ ] What may be put on it (gel, water)? Cleaning rules?
  Vaseline is used as the coupling medium (lab). Open: cleaning rules.
- [ ] Can it be fixed to the table so it does not slide under the probe?
  open.
- [ ] Is a kitchen scale or force sensor available to check contact force?
  open.

## F. People and approvals

- [ ] Supervisor's view on the evaluation list in `ROADMAP.md`:
- [ ] What approval is needed to scan a person's arm, and how long does it take?
- [ ] Is a second PC available for Slicer if the control PC is overloaded (D12)?
- [ ] Access to a 3D printer or workshop for changes to the mount, and its turnaround time:

## Sources (read 2026-11-28)

- libfranka CHANGELOG, tag 0.9.2 (local checkout)
- Panda datasheet, Franka Emika, May 2018: https://www.generationrobots.com/media/panda-franka-emika-datasheet.pdf
- Robotiq flange note (third party): https://blog.robotiq.com/knowledge/mounting-robotiq-2f-and-hand-e-grippers-on-franka-emika-robots
- Telemed MicrUs Pro User Guide Rev. 2.6: https://www.pcultrasound.com/resources/download/manuals/Guide_MicrUs-Pro_2.6.pdf
- Telemed product pages: https://pcultrasound.com/products/products_micruspro/ and https://pcultrasound.com/products/products_ewii/
- PLUS Telemed device: https://pluslib.readthedocs.io/en/latest/devices/DeviceTelemed.html
- RealSense D400 Series datasheet 337029-017: https://www.realsenseai.com/wp-content/uploads/2026/03/RealSense-D400-Series-Datasheet-Mar-2026.pdf
- Sun Nuclear 057A datasheet: https://www.sunnuclear.com/uploads/documents/datasheets/057A_datasheet_090823.pdf
