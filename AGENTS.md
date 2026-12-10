# OAK-Kamera: Arbeitsregeln

- **Bevorzugter Tiefenpfad der USB-OAK-D Pro (Nutzerwunsch 10.12.2026).**
  Bei neuen oder überarbeiteten Anwendungen OpenCV-Rektifizierung und
  StereoSGBM auf ROSmini mit dem gerätespezifischen Stereo-Profil bevorzugen,
  sofern Schnittstelle und Laufzeitbudget der Anwendung es erlauben.
  Den im RViz-Distanzfeld geprüften Pfad wiederverwenden. Wenn der Host-Pfad
  ungeeignet ist, stehen das OpenCV-Mesh mit Tiefenberechnung auf der Kamera
  und der geräteeigene Tiefenpfad als Alternativen zur Verfügung.
  [RViz-Start und Backend-Auswahl](../multi_arm_manipulation_UWA/docs/rviz_digital_twin.md)

- Nutzerauftrag30.11.2026: feste PRO-v1-Boards befestigt, bedruckte Fläche
  laut Nutzer3mm über Tischplatte. Regulärer OAK-Suchpfad verwendet die
  getrennte Hardwaredefinition `hardware_charuco_pro_v1.yaml` im Zellrepo:
  DICT_5X5_250,10x7Felder50mm/Marker36mm, IDs0–34 und50–84.
  Kamera-zu-Board-Posen von noch ausstehender Board-zu-Basis-Übertragung
  unterscheiden. Historische Basiswerte nicht als neue Boardframe-Werte
  exportieren. Native Optik und vorhandene Schwellwerte erhalten.

- Nutzerauftrag 26.11.2026. Im vorhandenen Fotodienst die statischen Modi
  `depth_hdr` (vier Stereo-Einstellungen mit je vier Frames, davon eine mit
  100 % IR-Punktprojektor) und `hdr_hq` (sechs native RGB-Frames je drei
  Belichtungen) anbieten. Geschwindigkeit mit der echten Kamera prüfen.
  Bildanzahl, native Auflösung und Stabilitätsprüfung bei Optimierungen
  erhalten. IR nur im dafür vorgesehenen Block und beim Ende ausschalten.
  Statische Programme mit gemeinsamem RGB-/Tiefengitter nutzen `rgbd_hq`.
  Dies ist ein zusammengesetzter, ausgerichteter Datensatz mit eigener
  Projektionsmetadatei und Aufnahmezeiten pro Eingangsbild.

- Nutzerauftrag 24.11.2026. In Fotoabläufen mit bekanntem festem Fokus
  Kamera-Neustarts vermeiden. Bei einzelnen OAK4-Aufnahmen Einlauf
  anhand der bestätigten Metadaten statt fester Pausen bestimmen.
  Bei wiederholten nativen Standardbildern eine Sitzung mit gemeinsamen
  Geräte-Lease verwenden und nur frische, nach dem Trigger gestartete
  Belichtungen speichern.

- Seit23.11. USB-OAK-D-Pro-AF am N100 gegenüber der OAK4 am zweiten Tisch
  montiert. Nutzerziel: beide festen Boards und gemeinsamer Arbeitsraum.
  Physische Ausrichtung durch Nutzer, danach eigene Fokus-/Posekalibrierung;
  nicht mit OAK4-ID/Intrinsics/aktiver Referenz vermischen. Nutzerwunsch
  23.11.: In der interaktiven Sechskamera-GUI die USB-Kamera während der
  Sitzung offen halten und nur auf Klick ein natives Bild speichern.
  Dafür `tools/usb_oak_board_stream.py` nutzen. Eigenständige Einzelbilder
  über `tools/usb_oak_photo.py`, gemeinsame N100-Lease erhalten.
  Anleitung N100_USB_PHOTOS.md. Erste Bilder4056×3040, Werksfokus126.
  Nutzerkorrektur23.11.: steiler nach unten und dafür kopfüber montiert.
  Rohbilder für Kalibrierung unverändert lassen; eine180°-Drehung zunächst
  ausschließlich für die Anzeige erzeugen/kennzeichnen. Extrinsics aus der
  endgültigen Montage neu bestimmen, alte Pose nicht durch Bilddrehen ersetzen.

- Explizites Library-Programm seit20.11.: **OAK4 camera calibration** ruft den
  Suchdienst auf und veröffentlicht dessen geprüften rechten Boardbezug als
  gemeinsame12h-Sitzung für Verbraucher. Der Suchdienst selbst aktiviert keine
  globalen Profile. Bedienung im Zellrepo docs/camera_library_program.md.

- Nutzerauftrag20.11.: zusätzlicher ChArUco-Suchmodus über vorhandenen Fotopfad,
  `capture --mode charuco`. Kleine Übersicht, Fokus-/Belichtungsreihe und
  gezielte native Aufnahme je festem Tischboard; über Marker-IDs unterscheiden,
  nicht über Bildseite. Bildlich beste Aufnahme und zum Fokusprofil passende
  Poseaufnahme getrennt ausweisen. Nur passende physische ID/Fokus/Auflösung-
  K/D für metrische Posen verwenden, Factory-/fokusfremde Pose nur grob.
  Existierende feste Basisbindungen erhalten; Kamera-Posekandidaten nicht
  automatisch aktivieren. Konfiguration config/oak4_charuco_search.json;
  pro Auftrag Quellen einfrieren. OAK4_CHARUCO_SEARCH.md beschreibt Grenzen.

- HDR seit18.11. auf Geschwindigkeit optimiert: native48MP/Mertens und
  Belichtungsstufen erhalten; Metadaten aus ImageManip desselben8K-ISP-Outputs,
  keine zweite Camera-Ausgabe im8K-Modus. Controls anhand kleiner Vorschau
  und zusätzlich jedes Vollbilds bestätigen; begrenzter Einlauf/Timeout,
  keine blinde Übernahme unbestätigter Belichtungen. Fusion aus RAM,
  parallele verlustfreie PNG-Level1-Archive. Timing pro Phase in metadata.json;
  Transaktions-Lease bis zum vollständigen Ergebnis halten. OAK4_PHOTOS.md.

- Optionaler HDR-Fotomodus seit17.11.: bestehenden Fotopfad `capture --mode hdr`
  nutzen; drei native Belichtungsstufen −2/0/+2EV bei festem ISO/Fokus/WB,
  Originalstufen erhalten. Mertens-Ausgabe ist ISP-Belichtungsfusion als8-Bit-PNG,
  kein radiometrisch kalibriertes RAW-HDR. Kamera/Szene statisch, keine
  Bewegungskompensation. Real am17.11. mit ISO100/400 geprüft: ISO100 kann die
  Basis wegen90ms-Grenze abdunkeln; ISO400 passt hier zur vollständigen Reihe,
  Schattenrauschen bleibt sichtbar. Kein pauschaler Qualitätsgewinn gegenüber
  HQ. Bestehendes HQ und gemeinsame Kamera-Lease erhalten. OAK4_PHOTOS.md.

- Gemeinsame RGB-D-Aufnahme seit16.11.: vorhandenes Fototool `capture --mode rgbd`,
  Anleitung OAK4_RGBD.md. ImageAlign auf entzerrtes RGB1280×960, tatsächliche
  Ausgabe-K/Zeiten/Masken sichern, gemeinsame Foto-Lease erhalten. Stereo bleibt
  nativ1280×800; Ausgabegröße nicht als höhere Tiefenauflösung ausgeben.
  Erste8Paare real geprüft; geometrische Genauigkeit/Objektpose noch offen.
  Offline-Boardprüfung16.11.: Prüf-RMS≤0,323px, aber SDK-Z gegen RGB-Boardebene
  etwa+11mm; Ursache/absolute Genauigkeit offen. Nicht pauschal korrigieren oder
  als Millimetergenauigkeit ausgeben. Details OAK4_RGBD.md, board-check-v1/.
  Mobiles Brett separat mit38mm/IDs75–91 auswerten; Nutzer-Linealmessung
  5Felder191mm am16.11. nur als unsichere Sensitivitätsannahme erhalten,
  nicht stillschweigend als globale38,2mm-Definition oder Tiefenkorrektur setzen.

- CPU-Objekttracking seit13.11. ist ein expliziter Kamera-only-Nutzer der
  bestehenden Foto-Lease. Opt-in-Stream1600×1200/10fps/Fokus116; eigeneWorker
  sauber schließen, keine konkurrierenden Kamerasitzungen stoppen. Bestehende
  GUI-Vorschau bleibt2000×1500/2fps. Ausgabe-K direkt aus Frame-Transformation,
  Factory-D und SDK-Bildalter erhalten; keine UR-Zeitsynchronisation behaupten.
  Zell-Anleitung docs/object_tracking.md; keine Armbewegung aus Tracking.

- Verifizierter Stand seit13.11.2026: OAK4-D R9/1479883285, LuxonisOS1.47.0,
  Agent0.28.0 und HostSDK3.12.0. Ausdrücklich freigegebenes OTA; Factorybackup
  identisch,15nativeStartzyklen plus kompletter stationärer Fünfkamera-Satz PASS.
  Details und Grenzen: OAK4_STABILITY_2026-11-13.md / HANDOVER.md.


- Wiederholbarer nativer Start-/Foto-Check: `tools/oak4_photo.sh check --count 3 --focus 116`.
  Bei erstem Fehler Ende, kein automatischer Reset/Update. Ein kurzer PASS nach
  Neustart ist keine dauerhafte Stabilitätsfreigabe. Rohdaten und Fehlerflags
  erhalten; laufende Kamerasitzungen/Dateisperren vor weiteren Tests beachten.


- Seit2026-11-12: Zell-App **UWA Camera Capture** nutzt bestehendenFotodienst
  mit `--mode standard --focus 116` (ein8K-Frame,keineHandheld-Mittelung).
  EigeneSDK-Vorschau `tools/oak4_board_preview.py` teilt `.capture.lock`;
  Wrapperende ist noch kein Nachweis der SDK-/Dateisperrfreigabe. Eigene
  Pipeline schließen und Freigabeabwarten, fremdeKameranutzererhalten.


## Vorhandener statischer HQ-Tiefenmodus (2026-11-12)

- HQ-Snapshot in RViz: `bash src/oak_camera_calibration/tools/oak4_photo.sh view-depth`
  aus Workspace. Eigene Domain65-Ansicht, Standardwolke optional; Datum/STATIC
  sichtbar, keine Kameraoffenhaltung und kein world-/Zelltransform. Nur Aufnahmen
  mit tatsächlicher rektifizierter `projection.K` anzeigen, keine Factory-K raten.

- Für statische Tiefenschnappschüsse den bestehenden Fotodienst verwenden:
  `bash src/oak_camera_calibration/tools/oak4_photo.sh capture --mode depth_hq`
  aus Workspace; ROS `/oak4/depth/capture_hq`, Trigger, Domain65/LOCALHOST.
- Native1280×800-Mono-Stereo,16Frames/Median mit Gültigkeits-/Stabilitätsmasken,
  keine Lochfüllung, Rohframes/Metadaten in `setup/oak4/depth/`. Belichtung/Gain
  beider Monos gehalten; RGB-ISO100 nicht als Tiefeneinstellung behaupten.
- Teilt Kamera-/Transaktionssperre und Dienst `uwa-oak4-photo.service` mit RGB.
  Kamera/Szene stillhalten, keine Roboterfahrten auslösen. Weniger Streuung ist
  kein Genauigkeitsnachweis; Maskierung kann die gültige Fläche verringern.
- Anleitung: OAK-Repo `OAK4_DEPTH.md` (Aufruf/Format/Grenzen/echte Prüfergebnisse).

## Wiederverwendbarer HQ-Fotodienst (2026-11-12)

- Für neue Standard-/HQ-/Vergleichsfotos den vorhandenen [Fotodienst](OAK4_PHOTOS.md)
  verwenden, keine neuen Einmalskripte im Chatverzeichnis anlegen.
- Einstieg aus Workspace: `bash src/oak_camera_calibration/tools/oak4_photo.sh capture`.
  ROS: `/oak4/photo/capture_hq` (Trigger), Domain65/LOCALHOST; weitere Modi/Status
  stehen in der Anleitung. Benutzerdienst `uwa-oak4-photo.service` wartet idle
  ohne Kamera; öffnet sie nur pro Foto. Laufzeit `.venvs/oak4`/`setup/oak4/bin/oakctl`.
- Native8000×6000, Sensor10fps und gegatete Einzelbilder; HQ ISO100, max90ms,
  acht Frames, fester Fokus/WB je Auftrag. Kein ungeprüfter1fps-Sensormodus.
- Bilder/Metadaten unter `setup/oak4/photos/`, keine privaten Fotos insGit.
  SDK-/ROS-Livenutzer exklusiv behandeln, keine fremden Dienste automatisch stoppen.
  Kamera/Szene stillhalten; kein bewegungskompensierter oder RAW-Kalibriermodus.

- Übergeordnete Regeln in `~/UWA_ws/AGENTS.md` beachten; Kommunikation auf Deutsch.
- Ziele, Profilentscheidungen, Gerätegrenzen, Messwerte und offene Punkte parallel
  in `HANDOVER.md` dokumentieren. Vorhandene Kalibrierungen und Nutzerdateien erhalten.
- Plattform dieses Rechners ist ROS 2 Lyrical / Ubuntu 26.04. Alte Jazzy-/
  `colcon_ws`-Beispiele sind historisch und vor Nutzung an die lokale Installation anzupassen.
- Auftrag vom 2026-11-09: echte Ethernet-OAK4 erkennen, fehlende Hostsoftware
  einrichten, Livebild sowie maximale Auflösung/FPS und Tiefe Qualität/Tempo testen.
- Kameratests erteilen keine Freigabe für UR-Bewegungen, Jogging oder automatische
  Hand-Eye-Sitzungen. Dafür weder Hardware-Roboter starten noch deren Parameter ändern.
- Gerätetyp und tatsächliche Sensorfähigkeiten abfragen; Modellnamen aus alten
  Launch-Dateien und GUI-Grenzen nicht als gemessene Hardwaregrenzen behandeln.
- Sensor-FPS, Pipeline-Ausgaberate und am Host empfangene FPS unterscheiden.
  Einstellungen und gemessene Ergebnisse pro Profil getrennt dokumentieren.
- Bestehende Netzwerkrouten/Internetverbindung erhalten. Firmware-Updates oder
  Gerätezurücksetzungen nicht als unbemerkte Nebenwirkung einer Treiberinstallation ausführen.
- Keine Passwörter, Tokens oder private Kamerabilder in Git aufnehmen.
