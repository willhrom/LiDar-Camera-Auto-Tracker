# Stage Follow

Keeps up to four Panasonic PTZ cameras, such as the AW-UE150 and the AW-UE50, on the speaker, using a Slamtec RPLIDAR C1 at the edge of the stage.
The lidar knows where people stand whatever the light does, and the cameras are steered by speed, so
that it starts, keeps up and stops smoothly. For Windows, Mac and Linux.

## Install

Get the file for your computer from **Releases**.

- **Windows:** open `Stage-Follow-Windows.exe`. It isn't signed by a registered developer, so Windows may
  warn you: click **More info**, then **Run anyway**. If the firewall asks, allow private networks. The
  window is drawn by Microsoft Edge.
- **Mac:** Apple-Silicon is for an M chip, Intel for older Macs. Unzip it and move **Stage Follow** to
  Applications. The first time, macOS refuses to open it for the same reason. Open **System Settings >
  Privacy & Security**, scroll down and click **Open Anyway**. When it asks to find devices on your local
  network, allow it: that's how it reaches the camera.
- **Linux:** unpack the `.tar.gz` and open `Stage-Follow`. It needs Chrome, Chromium, Edge or another
  browser. To use the lidar, run `sudo usermod -aG dialout $USER` once, then log out and in.

## Several cameras

Click **Add another camera** under step 2, up to four. Each has its own name, address, line-up, zoom and shot
style, so one can be tight and another calm. All of them follow the same person.

- The tabs choose which camera the setup is about. The keys 1 to 4 do the same.
- The big button and the space bar are for all cameras that are ready. The buttons above it are for one camera:
  let one hold, and frame it by hand, while the others keep following.
- Every camera has to be lined up from where it stands. Someone who stands still can have the spot saved for
  one camera after the other. The phone remote has a button for each camera.
- If one camera stops answering, the others carry on.
- The next time you open the app, it connects to the cameras by itself. That doesn't move them.

## Lining up alone, with a phone

In step 4, click **Do this from your phone** and scan the code. The phone has to be on the same network as the
computer. Then stand on a spot, frame yourself with the arrows and the zoom while you watch a screen that shows the shot,
and tap **Save this spot**. The phone can also start following and hold. It can't change the rest of the
setup. If the phone loses its connection, the camera stops turning. While it follows, it keeps following.

## When something looks wrong

Click **Save a recording** at the bottom of the setup, right after it happened. It saves the last 90 seconds in
Downloads: what the lidar saw, the setup of the stage and where the camera pointed. There's no picture, no sound
and no password in it.

- It follows somebody else: click the right person in the picture of the stage. Whoever was on stage beside them, or
  walks in between them and the lidar, isn't taken for them. It can still get it wrong if they swap places unseen.
- You're not in the middle of the picture: while it follows, use the arrow keys, **Shift the shot**, or the arrows on
  the phone. If you're too far left, press left. It stays that way for that camera.
- The shot slides past someone who stops: lower **Look ahead** under **Fine-tune**. If it trails too far behind,
  raise it.

## Next to other programs

It's made to share a computer, for example with the one that plays your tracks. On the computer it was tested on,
it used less than a tenth of one processor core and about 65 MB of memory with four cameras, plus the window.

## A computer on two networks

If a computer is on more than one network, step 1 and step 3 show a **Network** choice: one for the other
computer, one for the camera. They can differ. **Automatic** leaves it to the system. Once you choose one,
Stage Follow only uses that one, and says so if it's unplugged instead of trying another. Under the choice you
can see which network the camera is really connected through. Two networks that use the same addresses (such
as 192.168.0.x on both) only work with a choice, and are best avoided.

## Updates

The app looks for a new version on GitHub when it opens and every few hours. At the bottom of the setup it
then says so, and **Update and restart** installs it. It never updates by itself or while it follows, and
your setup stays. This only works if the project on GitHub is **public**. To publish a version, raise
`VERSION` in `main.py` and upload the files. After an update a Mac may ask about the local network again.

## Set up a stage

1. **Lidar.** Set the C1 level halfway up one side of the stage, about 37 inches (95 cm) up, with its arrow
   pointing upstage, away from the audience.
   That is just over
   a table and below most gestures. At chest height it works too, but arms pull at the shot a little. Anything taller than the lidar hides whoever is behind it.
   Plug it in and click **Connect**.
2. **Stage.** Choose which side the lidar is on and type the size of the stage. Clear the stage and click **Learn the empty stage**. If it isn't a
   rectangle, choose **Other shape** and click **Walk the edge**: someone walks once around it, a foot
   inside the edge, and the lidar draws the outline. On a wide stage, walk around the part that the
   speaker uses, within about 30 ft of the lidar. **Edit areas** lets
   you drag the corners to the real edges, and mark off places that don't count, such as a band.
3. **Camera.** Enter its network address and connect. It senses the camera's speed
   and delay by itself, whenever the camera moves.
   Set the camera's zoom-linked pan/tilt speed to off if you can. If it's on, the app adapts, but needs
   about a second of movement after each zoom.
4. **Line up.** Someone stands still, you frame them, you click **Save this spot**. Do 4 to 6 places
   spread over the whole stage.
5. **Follow**, or the space bar. The space bar also hands the camera back to you.

The window opens one step at a time and folds the finished ones. Click a step to open it again. While the
camera follows, the setup is locked. **Hide setup** leaves just the stage and the controls.

Color always means a state: green is following, amber has lost sight of them and holds the shot, red needs
your help. The meter at the lower right shows how far the speaker is from the middle of the shot.

## Two computers

The lidar can be on one computer and the control on another, in any mix of Windows, Mac and Linux. Put the
same version of Stage Follow on both, and connect both to the same network, by cable.

1. At the stage, connect the lidar and click **Control from another computer**. Leave the window
   open. If the system asks whether Stage Follow may accept incoming connections, allow it. From then on it
   starts sending by itself whenever the app is opened.
2. At the controls, choose **Lidar on** that computer's name and connect. If it isn't listed, choose
   **Lidar on another computer...** and enter the address that the first one shows.

Everything else is done at the controls. If the connection or the lidar's cable drops, the shot
holds, and both sides reconnect by themselves. Anyone on that network could receive the lidar's
readings, which only show where things stand.

Try it all first with **Try it on a practice stage** and **Use a practice camera**.

If the lidar gets moved, learn the empty stage again and line up again.

## Good to know

- It tells people apart only by where they are. If two people meet, check who is highlighted after,
  and click the right one.
- Someone hidden for more than a few seconds is lost. The shot holds, and picks them up when they
  come out close by.
- Frame a bit wider for someone who walks fast. In simulated shows a 6 ft wide shot kept people in
  the frame far better than a 4 ft one.
- Zoom with the buttons under **Shot**, or the + and - keys. It also works while the camera follows. The
  saved spots stay valid.
- If the shot feels nervous, choose **Calm** under Shot. It then trails a bit more. **Lock** is the most accurate and the most restless. **Tight** is close
  behind it. **Glide** is
  closer than **Natural** and just as gentle.
- Turning the camera with a Panasonic controller while it follows makes the two fight. Press the
  space bar first.
- If the computer or the network fails while the camera is moving, the camera may keep turning until
  someone stops it. Keep a controller at hand, and use a wired network.

## Run or build it yourself

    python3 -m pip install -r requirements.txt
    python3 main.py

`python3 -m unittest test_stage` runs the tests, and `python3 shows.py`
plays 20 simulated shows and scores the shot. GitHub builds the apps on every upload.

## Credits

The finished app contains software by others. Their licenses are in the app, under **Credits**.
