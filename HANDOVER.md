# OAK4-Einrichtung und Live-/Grenztests

## Live-Stereotiefe für das RViz-Distanzfeld, 09.12.2026

- Die neue USB-Stereo-GUI nutzt den temporären Worker `usb_oak_stereo_calibration_worker.py` am N100. Beide Mono-Sensoren liefern native unrektifizierte Paare mit Belichtungsstarts aus demselben Gerätezähler. Snapshot-GUI und RViz teilen die vorhandene USB-Kamerasperre weiterhin. Realtest mit automatischer Belichtung bis 10 ms, 0,017 ms Paarversatz und anschließender Freigabe bestanden. [Anleitung](N100_USB_PHOTOS.md#unrektifizierte-stereo-paare-für-die-mono-kalibrierung)

- Reale USB-A/B-Prüfung Standard gegen Mesh um 19:54 AWST. In gleichbleibender mobiler Boardstellung etwa +113 mm medianer Fehler bei beiden Profilen auf gemeinsamen Pixeln. Der absolute p90-Fehler wächst mit Mesh von 0,21 m auf 4,95 m. Am festen Board beträgt der Median +50 bzw. +51 mm. Mesh wurde nicht übernommen, USB-Lease nach beiden Aufnahmen wieder frei. [Messung](../../setup/logs/uwa-live-distance-field/20261209-mesh-ab/comparison.json)

- Offline-A/B der Rektifizierung auf einem unrektifizierten USB-Stereopaar vom 26.11. Bei 468 identischen SIFT-Paaren sinkt der Median der vertikalen Restabweichung mit Werks-Verzeichnungsmodell von 0,47 auf 0,21 px. Eine neue unveränderte Boardstellung reicht für den metrischen Vergleich von Standard- und Mesh-Profil. [Archivpaar](../../setup/n100/ros-camera/captures/depth-holes-20261126-1548-passive/)

- Seitlicher Vergleich um 19:25 AWST. Mobiles Board auf gleicher Tischhöhe rund 41 cm nach Welt+Y versetzt. Bei 1,450 m Referenztiefe +66 mm USB-Fehler und −0,91 px äquivalenter Disparitätsrest, gegenüber +116 mm und −1,51 px bei 1,469 m in der vorherigen Bildlage. Eine globale Ein-Pixel-Korrektur würde den Tiefenfehler je nach Bildlage unterschiedlich reduzieren. USB-Kamera wieder frei. [Positionsvergleich](../../setup/logs/uwa-live-distance-field/20261209-mobile-board-third/second-third-comparison.json)

- Zweite mobile PRO-Stellung um 18:11 AWST auf Nutzerwunsch. 36 ChArUco-Ecken, zwölf Tiefenframes, +116 mm medianer Fehler bei 1,47 m Referenz-Z. Eine konstante Disparitätskorrektur um 1 px würde an dieser Position nur rund 75 mm erklären. Als folgender Vergleich ist ein seitlicher Versatz bei gleicher Tischhöhe und ähnlicher Tiefe vorgesehen. USB-Kamera wieder frei. [Auswertung](../../setup/logs/uwa-live-distance-field/20261209-mobile-board-second/usb-mobile-board-validation.json)

- Mobile-PRO-Aufnahme um 17:55 AWST auf Nutzerwunsch. 31 Marker und 48 Ecken im USB-RGB, 12 Tiefenframes und ein Paar rektifizierte Mono-Bilder. Medianer Z-Fehler +37,19 mm bei Referenz-Z 1,036 m. Sparse Triangulation und dichte SDK-Tiefe ergeben an 20 gemeinsamen Markerecken jeweils etwa +39 mm. Fixes und mobiles Board entsprechen im aktuellen Profil einem Disparitätsrest von etwa −1 px. Beide Kameras wieder frei. [Nachweis](../../setup/logs/uwa-live-distance-field/20261209-mobile-board/usb-mobile-board-validation.json) · [Mono-Vergleich](../../setup/logs/uwa-live-distance-field/20261209-mobile-board/usb-mono-cross-check.json)

- Zusatzauftrag: `--ir-intensity` steuert den Punktprojektor der eigenen Live-Sitzung, standardmäßig 0,35. Der Worker meldet die SDK-Quittung und setzt die Leistung beim Ende auf null. Ein gescheiterter Einschaltversuch lässt den Tiefenstream passiv weiterlaufen. 68 Tests und 22 Subtests bestanden. Die aktive Benutzersitzung belegt die Kameras, der neue Live-A/B-Vergleich ist ausstehend. [Arbeitsprotokoll](../../work/live-distance-field-20261209.md)

- `oak_live_depth_worker.py` liefert passive rektifizierte Tiefe in `uint16`-Millimetern mit den Projektionsdaten des tatsächlichen Frames und seiner Extrinsik zur RGB-Optik. Auf ROSmini und über die bestehende SSH-Verbindung zum N100 nutzbar. Die Liveansicht verwendet die bestehenden Kamerasperren und schließt ihre Sitzungen beim Ende. [RViz-Bedienung](../multi_arm_manipulation_UWA/docs/rviz_digital_twin.md#live-distance-field-of-the-real-cell)
- Beide Kameras erreichten im gemeinsamen Live-Lauf bei 640 × 400 rund 10 fps. Gültiger Tiefenanteil im Median 55 % an der Ethernet-OAK4 und 66 % an der USB-OAK-D Pro. Kamerafreigabe nach dem Schließen verifiziert. OAK-Suite mit 65 Tests und 22 Subtests bestanden. [Messung](../../setup/logs/uwa-live-distance-field/20261209-dual-rviz/summary.json)

## Neue OAK4-Montage, 01.12.2026

Der Nutzer hat die Ethernet-OAK4 vom Stativ an einen neuen Montageort versetzt.
Die frühere OAK4-Sitzung ist aus dem aktiven Pfad herausgenommen und im
Montageordner gesichert. Das aktuelle Standardbild um 18:11 AWST bei Fokus 107
zeigt den Arbeitsbereich mittig, das rechte Board am oberen Bildrand
angeschnitten (20/35 Marker), das linke Board vollständig im Bild mit einer
durch den Arm verdeckten Ecke (34/35 Marker). Empfehlung aus der Projektion:
Blick rund 11° zum oberen Board kippen.
[Arbeitsprotokoll](../../work/oak4-remount-20261201.md).

Kontrollaufnahme nach dem Kippen um 18:15 AWST: rechtes Board vollständig
mit Rand und 35/35 Markern, Karton und beide Greifer im Bild. Ausrichtung
zum Festziehen geeignet. Standardbild mit hartem Schatten und vorläufigem
Prüf-RMS von 2,59 px.

Nach Nutzerbestätigung der festen Halterung wurde die rechte Tischreferenz
für die Ethernet-OAK4 neu bestimmt. Der Standardfit lag bei 2,92 px, die
reguläre ChArUco-Suche bestand bei Fokus 107 mit 35 Markern und 1,9335 px
Prüf-RMS. Gemeinsame Sitzung von 01.12. 18:17:46 bis 02.12. 06:17:46 AWST.
Aktive Sitzung und Pose-Hash geprüft, USB-Sitzung unverändert. Foto-Lease
und Workflow freigegeben.
[Kalibriernachweis](../../setup/calibration/oak4_remount_20261201/final-calibration/progress.json).

## Einzelne unpassende Stereo-HDR-Gruppe, 01.12.2026

Beim Kartonlauf um 12:14 AWST brach `rgbd_hq` schon während der
Belichtungsmessung ab. Eine Gruppe aus linkem, rechtem und Tiefenbild
bestand die gemeinsame Prüfung von Gerätezeit und Frame-Nummer nicht.
Die vorherige Fehlermeldung protokollierte keine Einzelwerte. Der gleiche
Fehler findet sich im Archiv vom 30.11. um 16:01 AWST.

Stereo-HDR verwirft solche Gruppen in `depth_hdr` und `rgbd_hq` innerhalb
der bestehenden Frist von sechs Sekunden je Abschnitt. Zulässig bleiben
höchstens 12 ms Gruppenspanne, 2 ms zwischen rechtem Bild und Tiefe und
eine identische Frame-Nummer für diese beiden Bilder. Anzahl und Metadaten
der zuletzt verworfenen Gruppe sind nun auch bei einem Abbruch verfügbar.
52 Offline-Tests bestanden, einschließlich Fortsetzung nach verworfenen
Gruppen und Abbruch bei Ablauf der Frist. Der Kamera-Einzelcheck um
12:18 AWST über denselben Karton-Hook ergab 16 Tiefen- und 18 Farbbilder.
In diesem Check wurde keine Gruppe verworfen. OAK4-Lease wieder frei.
[Aufnahmebeleg](../../setup/tasks/carton-rgbd-retry-20261201/camera-check/metadata.json).

## Rechte Boardlage nach Vollflächenverklebung erneuert, 30.11.2026

Nutzer löste das rechte Board ab und verklebte es vollflächig neu. Vorige
rechte Boardlage und beide externen Sitzungen widerrufen. Neue automatische
Wrist-Reihe mit41Bildern/33Fit/8Prüfung abgeschlossen, feste aktuelle Optik
beibehalten; Boardfit besteht0,245410px/1,636718mm/0,211256°. Neue rechte
Boardzuordnung registriert, linke und physische Basisrelationen unverändert.

OAK4-Suche mit passender107-/8K-Optik:35Marker/1,88224px. Nach neuer
Boardregistrierung aus unveränderten nativen Markerecken mit aktuellen
Quellenhashes erneut berechnet und regulär validiert. Ein voriger Lauf
mit bereits überholtem Basisdateihash wurde korrekt verworfen. Keine
alten Basis-Poseableitungen übernommen; ursprüngliche Aufnahmezeiten
erhalten. OAK4-Sitzung gültig30.11.15:50:08–01.12.03:50:08AWST.
USB-OAK frisch112/4056x3040 aufgenommen:35Marker/0,785702px,
gültig30.11.15:52:46–01.12.03:52:46AWST. Beide regulären Validatoren
bestanden; bestehende2px-Grenze, Intrinsics und Kameradaten unverändert.

Nachweise `setup/calibration/pro_board_right_rebond_20261130/`, endgültiger
Library-Lauf `pro-boards-right-rebond-oak-20261130-02`. Kameras und Leases
freigegeben. Keine Schutzänderung oder weiterer Dienstneustart. Frühere
Sitzungsfristen der folgenden Abschnitte sind historische Nachweise.

## Frische PRO-Registrierung: USB erfolgreich, OAK4 offen, 30.11.2026

Neue PRO-Boardbezüge nach abgeschlossener automatischer Wrist-Reihe im
Zellrepo als `registered` übernommen. Akzeptierte physische Basisrelationen
bleiben bestehen. Rechtes Wrist-Optikprofil separat erfolgreich neu geprüft;
gemeinsame Runtime-Aktivierung nach konkreter Nutzerfreigabe am30.11.
15:13AWST abgeschlossen. Nur Optikjoint/Modellsignatur geändert, Kollisions-
körper und Schutzparameter identisch; Schutz RUNNING, keine aktiven Fahrziele.

USB-OAK: frischer regulärer Fit mit35Markern/0,885387px Prüf-RMS,
Fokus112/4056x3040/ID18443010314F3B1300. Gemeinsame USB-Sitzung gültig
30.11.14:58:31 bis01.12.02:58:31 AWST, Quellen und Frist erneut validiert.
OAK4:35Marker erkannt, natives Standardbild Fokus107 mit2,738623px und
Suchbild desselben gültigen Fokusprofils mit2,271838px; ISO400-Bild mit
kürzerer Belichtung weiterhin2,298977px. Bestehende2px-Grenze unverändert;
keine OAK4-Sitzung veröffentlicht. Linkes Board besteht mit1,261211px,
ersetzt jedoch nicht die rechte Referenz. Ursache offen, Optik-/Bildmodell
gezielt weiterprüfen. Diagnose mit inneren ChArUco-Ecken und Homographie
ist keine Freigabe und kein Ersatz für die reguläre Marker-Prüfung.

Nachweise `setup/calibration/pro_boards_20261130/` und Library-Läufe
`pro-boards-oak-20261130-01`, `pro-boards-usb-20261130-01`.
Keine Detektor-/Optik-/Schwellwertänderungen, Firmwareänderung, Roboterfahrt
oder N100-Schutzänderung. Aufnahmen geschlossen und Kamera-Leases freigegeben.

## OAK-Registrierung nach automatischer Wrist-Boardanbindung, 30.11.2026

Nutzer möchte zuerst das bewährte automatische Gerüst mit Armfahrten um die
neuen festen Boards nutzen. OAK-Registrierung ausdrücklich danach. Nutzer
weist darauf hin, dass sich die OAK4 übers Wochenende/thermisch gesetzt haben
könnte; kein unabhängig gemessener Versatz. Die alte OAK-Pose wird deshalb
nicht als verlässlicher Anker für die Boardübertragung benutzt. Neuer
Wrist-Boardlagenfit im Zellrepo hält Intrinsics/Hand-Auge fest und benutzt
keine externe Kamerapose. Keine OAK-Optik-/Profiländerung oder neue Aufnahme
durch diese Softwarevorbereitung. Details im Zellrepo
`docs/automatic_pro_board_reference.md`.

## Befestigte PRO-Tischboards, regulärer Suchpfad, 30.11.2026

Nutzer bestätigt beide neuen Boards befestigt, bedruckte Oberfläche3mm über
Tischplatte. `config/oak4_charuco_search.json` friert jetzt die eigene Quelle
`src/multi_arm_manipulation_UWA/uwa_cell_description/config/hardware_charuco_pro_v1.yaml`
ein: DICT_5X5_250,10x7Felder50mm, Marker36mm, links0–34/rechts50–84.
Neue Basisdatei `pro_boards_20261130/base_bindings.json` enthält bis zur
Frameübertragung keine Altmatrizen. Suchdienst darf Kamera-zu-Board-Fits
berechnen; daraus keine fertige Roboteranbindung ableiten.

110 gezielte Offline-Tests im gemeinsamen Nachlauf bestanden. Regulärer
Detektor am gespeicherten nativen12:18-Fotosatz: je35Marker/54Ecken pro Board
und Kamera. Prüf-RMS OAK4 links1,769/rechts2,225px, USB links0,461/rechts1,054px.
OAK4 rechts bleibt oberhalb2px; bei anschließender Registrierung gezielt
prüfen. Keine Schwellwert-/Optikänderung oder Kamera-/Roboteraktion dafür.
Nachweis `setup/tasks/pro-board-runtime-20261130/`, Ablauf im Zellrepo
`docs/pro_board_commissioning.md`. Neue Board-zu-Basis-Anbindung und
Veröffentlichung beider12h-Referenzen noch ausstehend.

## Program-Library-Profil `rgbd_hq`, 26.11.2026

Gemeinsame statische Qualitätsaufnahme im bestehenden Fotodienst für
**Object scan** und die optionale Tiefenevidenz beim Karton. 4×4 Stereo
mit aktivem mittleren Block und 3×6 RGB werden in derselben Gerätesitzung
erfasst. ImageAlign liefert für jedes Tiefenbild das entzerrte CAM-A-Gitter.
Die tatsächliche Ausgangsgröße und Projektion werden gegen die RGB-Frames
geprüft. Der Projektor wird vor den Farbstufen ausgeschaltet. Der
zusammengesetzte Datensatz hat eigene `hq`-Dateiverweise und je Stufe
bestätigte Eingangszeiten, während historische RGB-D-Datensätze ihre
Paar-Metadaten behalten. Neuprüfung an der echten OAK4 im abgeschlossenen
Auftrag `setup/tasks/library-hq-capture-20261126/`.
[Bedienung und Datenformat](OAK4_RGBD.md)

## 4×4 Stereo-HDR und schnelles 3×6 RGB-HQ-HDR im Fotodienst, 26.11.2026

Nutzerauftrag umgesetzt als `depth_hdr` und `hdr_hq` in der vorhandenen
CLI und als `/oak4/depth/capture_hdr` beziehungsweise
`/oak4/photo/capture_hdr_hq` im Benutzerdienst. Beide Modi verwenden
die gemeinsame Kamera-Lease. Der Dienst wurde bei freier Lease neu geladen.
Beide neuen ROS-Trigger lieferten danach mit der realen OAK4 erfolgreiche
Datensätze. Zweiter Stereo-Lauf 8,55 s bis zur vollständigen Ausgabe.

`depth_hdr` kombiniert vier Stereo-Blöcke mit je vier Frames und einer
einmaligen IR-Umschaltung auf 100 % für die mittlere Belichtung. Die
Steuerung prüft die tatsächlichen Mono-Belichtungen und Neuheit der
gepaarten Daten. Stufenkonflikte bleiben ungültig, zum Ende erfolgt
ein bestätigter Projektor-Aus-Befehl. Erstaufnahme 9,02 s vom Workerstart
bis zu den fertigen Dateien, davon 8,38 s Kamerasitzung und 0,48 s Fusion.
42,57 % gültig im Gesamtbild und 88,56 % im zuvor markierten
Kartonboden-Ausschnitt. Abdeckung ist kein absoluter Genauigkeitsnachweis.
Für dieselben vier Rohstufen sank die Zeit der zeitlichen Mediane von
2,49 auf 0,40 s. Ergebnisse aller ausgegebenen Arrays waren identisch zum
vorherigen Algorithmus, auch in Stichproben von 4 bis 32 Frames.
[Stereo-Ergebnis und Metadaten](../../setup/oak4/depth/20261126-164435-depth_hdr-c4f85930/)

`hdr_hq` triggert sechs Vollbilder je Stufe blockweise im Gerät und sendet
bei 10 Hz jedes dritte Sensorbild über Ethernet. Alle 18 Bilder behalten
48 MP. Belichtung, ISO, Fokus und Weißabgleich wurden je Vollbild bestätigt.
Das OpenCV-Mertens-Verfahren läuft mit vier statt zwei Threads. Der reale
Lauf mit Fokus 107 dauerte 20,45 s statt 25,68 s im vorigen 3×6-Versuch.
Kamerasitzung 12,05 statt 14,10 s, Mertens-Fusion 6,16 statt 9,33 s.
Am früheren Datensatz separat 7,83 s Fusion mit zwei Threads und 5,74 s
mit vier Threads. PNG-Level 1 und die drei verlustfreien Stufenarchive
bleiben das Ausgabeformat.
[Neuer 48-MP-Datensatz](../../setup/oak4/photos/20261126-164535-hdr_hq-68b4e5fd/)
[OpenCV-Zeitvergleich](../../setup/tasks/oak-fast-modes-20261126/opencv-benchmark.txt)

## Kurze HQ-Serien und 100 % IR am Kartonboden, 26.11.2026

OAK4-Pro bei 10 Hz, feste 3,352 ms und ISO 200. Manuell markierter,
rektifizierter Ausschnitt mit 9.694 Pixeln im sichtbaren Kartonboden.
Je acht Frames, davon mindestens sechs übereinstimmende Messungen, liefern
im Ausschnitt 0,87 % gültige Tiefe bei IR aus, 81,64 % bei 50 % und 86,73 %
bei 100 %. Ganzes Bild 32,28 / 38,84 / 41,80 %. Wiederholung IR aus ergibt
1,67 % im Ausschnitt und 32,51 % im Bild. Gemessen wurde die Abdeckung,
ohne unabhängige absolute Tiefenreferenz. Der Projektor war zum Ende aus.
[Markierter Kartonboden und Gültigkeitsmasken](../../setup/tasks/oak-short-hq-20261126/erste-serie/kartonboden-ir.png)

Zwölf Umschaltungen in einer offenen Pipeline bei konstant 3,352 ms.
SDK-Aufruf 3,8–12,4 ms. Erstes passendes Stereo-Bildpaar am Host nach
271–359 ms beim Einschalten und 87–177 ms beim Ausschalten. Identifikation
über das IR-Muster der rechten Mono-Kamera, jeweils mit Bestätigung durch
das nächste Bild. Zeitbezug ist Start des SDK-Aufrufs. Die Verzögerung
enthält den 10-Hz-Aufnahmetakt und den Bildtransport.

Aus denselben Serien offline verglichene Settings bei 0,838 / 3,352 /
13,408 ms. Gültige Tiefe am Kartonboden / im Gesamtbild beträgt
0,52 / 30,37 % bei 1×16 passiv, 8,46 / 36,36 % bei 3×6 passiv und
81,59 / 41,66 % bei 3×6 mit aktiver mittlerer Stufe (100 %). 4×4
(drei passive Belichtungen plus mittlere aktiv bei 100 %) liefert
83,54 / 42,34 %, mit dem anderen 4er-Blocksatz 82,62 / 42,52 %.
4×8 mit denselben Settings liefert 82,69 / 42,08 %. 8×4 gemischt
liefert 85,76 / 37,96 %. Zeitliche HQ-Prüfung je Setting, anschließend
Konsistenzprüfung zwischen den Settings. Abdeckung aus ruhender Szene,
kein Betriebsmesswert für die Dauer des jeweiligen Aufnahmerezepts.
[Alle Werte und Umschaltungen](../../setup/tasks/oak-short-hq-20261126/erste-serie/auswertung.json)

RGB-HQ-HDR separat real geprüft: 48 MP, je sechs Aufnahmen bei 4,203 /
16,812 / 67,248 ms, ISO 400 und Fokus 107. Je Stufe werden sechs
Bilder gemittelt, anschließend Mertens-Belichtungsfusion der drei Stufen.
18 bestätigte unterschiedliche Frames. Laufzeit 25,68 s inklusive
Verarbeitung und Ausgabe. **Object scan** verwendet weiterhin den
schnelleren RGB-HDR-Aufnahmepfad. [RGB-HQ-HDR-Vorschau](../../setup/oak4/photos/20261126-162925-hdr-8c592837/hq-hdr-vorschau.jpg)

## RGB-HDR und Stereo-Belichtungsreihen, 26.11.2026

Nutzer wünscht RGB-HDR für die statischen Aufnahmen. **Object scan** verwendet
jetzt OAK4 `rgbd_hdr` für die erste Ansicht, weitere OAK4-Ansichten als
native 48-MP-Belichtungsfusion. Die Übersicht bewahrt alle RGB-Stufen,
das normale RGB-D-Sample und die dem mittleren RGB-HDR-Bild zugeordnete
Tiefe auf. Aufnahme und lokales Laden der passenden Tiefe über den echten
Scan-Fotopfad geprüft, ebenso ein natives Detailbild. Zeitabstand von RGB
und Tiefe der mittleren Stufe 1,73 ms. Der lokale Program-Library-Server
wurde bei freiem Auftragslock neu geladen, vorhandener Scan und Katalog
per HTTP geprüft. [Bedienung](OAK4_RGBD.md)

Separater Stereo-Versuch am ruhenden Zellbild, OAK4, ISO 200. Je 16 Frames
bei 0,825 / 3,303 / 13,212 ms ergeben 23,57 / 30,52 / 26,10 % gültige
HQ-Tiefenpixel. Wiederholung der mittleren Stufe 30,47 %. Fusion der pro
Stufe stabilen Tiefen ergibt 36,01 %. Unterschiede zwischen Stufen über
`max(10 mm, 1 %)` setzen 2,04 % der Bildpunkte auf ungültig. 7,43 %
werden gegenüber der mittleren Stufe neu gültig, 1,94 % ihrer gültigen
Punkte werden verworfen (jeweils relativ zum Gesamtbild).
[Stereo-Belichtungsvergleich](../../setup/tasks/oak-stereo-hdr-20261126/oak4/vergleich.png)

Aus den Werksdaten geht hervor, dass die Ethernet-Kamera ebenfalls das
Pro-Modell ist (`OAK-4-PRO-AF`). Bei beiden Pro-Kameras wurde der eingebaute
IR-Punktprojektor mit gleicher Belichtung und 16 Frames je Stufe aus →
50 % → aus gemessen. HQ-Abdeckung OAK4 30,29 → 36,69 → 30,63 %, USB-OAK-D
Pro AF 50,50 → 54,12 → 50,98 %. Auf gemeinsam gültigen OAK4-Pixeln beträgt
das 95. Perzentil der absoluten Tiefendifferenz zum ersten Aus-Zustand
19 mm bei IR an und 9 mm bei erneut aus. Damit sind Abdeckung und
Einfluss auf Messwerte an dieser Szene belegt. Ein absoluter Tiefenfehler
wurde hierbei nicht vermessen. Der Projektor endete nach beiden Tests
ausgeschaltet. Stereo-Belichtungsfusion und IR-Versuche sind reproduzierbare
Kameraproben im Aufgabenordner, ohne Umstellung der laufenden Tiefenprofile.
[Rohdaten, Einstellungen und Statistiken](../../setup/tasks/oak-stereo-hdr-20261126/)

## Tiefenlücken im aktuellen Zellbild, 26.11.2026

Aufnahmen ca. 15:47–15:48 AWST. OAK4 `depth_compare` bei 1280×800
in der rektifizierten rechten Ansicht. Im einzelnen Stereo-Tiefenbild
sind 46,26 % der Pixel gültig, im HQ-Ergebnis 30,71 %. In der 16er-Serie
haben 39,82 % aller Pixel durchgehend null gültige Stereoausgaben,
18,67 % haben 1–11 gültige Ausgaben und 10,80 % haben mindestens 12
gültige Ausgaben, scheitern aber an der Stabilitätsprüfung. Die Lücken
sind bereits vor der HQ-Fusion sichtbar. [Stereo-Vergleich](../../setup/oak4/depth/20261126-154704-depth_compare-8f6113e9/comparison.png)

Die separate OAK4-RGB-D-Aufnahme bei Fokus 107 hat 51,63–51,92 % gültige
Tiefe über die gesamte auf RGB ausgerichtete Fläche. In vier Frames hat
eine Stichprobe innerhalb des hinteren Schachbrettmusters 100 % gültige
Tiefe, eine Stichprobe der glatten vorderen Tischfläche 5,86–9,44 %.
Die Bereiche auf dem 1280×960-Gitter sind bei halboffenen Pixelgrenzen
`x=556:636, y=304:366` und `x=340:404, y=658:726`. Die Beobachtung passt
zu fehlender lokaler Struktur für passives Stereo. Einzelne Lücken lassen
sich aus diesen Bildern allein keiner bestimmten Ursache zuordnen.
[Farbbild, Tiefe und Überlagerung](../../setup/oak4/rgbd/20261126-154736-rgbd-bd1891a8/preview.png)

Die gegenüber montierte OAK-D Pro AF liefert im vorhandenen USB-Stereotest
bei ausgeschaltetem IR-Projektor 76,09 % gültige Pixel im gespeicherten
640×400-Einzelbild. Die Vorschau dreht Farbe und Tiefe zur Anzeige um 180°.
Farbe und Tiefe haben eigene Bildfelder. Blickwinkel, Auflösung und Profile
unterscheiden sich von der OAK4. Die Messung beschreibt die Bildabdeckung
der jeweiligen Aufnahme. [USB-Vergleich und Rohdaten](../../setup/n100/ros-camera/captures/depth-holes-20261126-1548-passive/)

## USB-Referenz für den Zweikamera-Kartongriff, 24.11.2026

Das Zellprogramm **Supported carton grasp** nutzt nun optional die zweite
OAK-D Pro AF über den vorhandenen N100-Einzelfotopfad. Reine Kameraaufnahme
um11:31AWST, Geräte-ID18443010314F3B1300/Fokus112/native4056×3040:
16rechte Tischboardmarker und1,1907px Prüf-RMS. Eigene zwölfstündige
Referenz unter `setup/skill_library/carton-usb-camera-session.json`, gültig
bis23:31:11AWST. Optik aus der gesonderten Paarmessung vom23.11., keine
globale Profil-/Werkskalibrierungsänderung. Rohbilder ungedreht erhalten.
Die beiden aktuellen Kartonfits zeigen noch eine180°-Frame-Mehrdeutigkeit;
keine Genauigkeitsverbesserung oder Realfahrt aus der neuen Perspektive
nachgewiesen. Gemini bestätigte die Anwesenheit an der OAK4-Projektion.
Details und Rückfallregeln im Zellrepo `docs/carton_multiview.md`, Nachweise
`setup/tasks/carton-multiview-20261124/`. Nutzer hat für diese Auswertung
Bildausschnitte/Overlays an Hydrogen über Antigravity ausdrücklich erlaubt.

## Headless-Standardbilder für Programme, 24.11.2026

Die Kartonbibliothek hält die native OAK4-Pipeline mit Fokus 107 während
Registrierung und offener Einfahrt offen. Zwei reale Auslösungen in
derselben Sitzung ergaben 0,66 s bis zum Host und 2,56 sowie 2,51 s bis
zum nativen PNG. Einzeltransaktionen mit festem Fokus verwenden denselben
Worker unter der bisherigen Lease. Beim Kaltstart prüfen drei fortschreitende
Vorschauframes Fokus, Belichtung und Weißabgleich vor dem eigentlichen
nativen Trigger. Die vollständige Tischboard-Kalibrierung im isolierten
Library-Test dauerte 9,44 s und erreichte 17 Marker bei 1,35 px
Prüf-RMS. [Nachweise](../../setup/calibration/oak_pipeline_20261124/)

USB-Fallback ohne GUI prüft drei fortschreitende native Frames mit
dem initial gesetzten Fokus nach dem Belichtungseinlauf. Verglichen am
N100 bei Fokus 112 ergaben sich 14,88 s gegenüber 15,06 s mit demselben
Boardbefund. Die übernommene Datei ist bytegleich zum geprüften Kandidaten.
Die Ausgangsdatei liegt auf dem N100 in
`~/uwa-camera/results/pipeline-20261124/usb_oak_photo.before.py`.

## Optische Posen beider externen Kameras, 23.11.2026

Das rechte feste Tischboard ist der vorläufige gemeinsame Bezugspunkt.
Die 15 Sechskamerasätze `20261123_143953_b34a17a2` ergeben am aktuellen
Montageort einen Abstand von 2,138 m zwischen den Farbkameras. OAK4 mit
Fokus 107, 8000 × 6000; USB-OAK mit Fokus 112, 4056 × 3040. Die für
die USB-OAK angepasste Brennweite beträgt 3048,55 px. Die Stereo-Gegenprobe
nur mit dem mobilen Board unterscheidet sich um 20 mm Translation und
0,62° Rotation. Transformationsrichtung, Achsen, Intrinsics, Bildmessungen
und Prüfnachweise stehen im [Ergebnisbericht](../../setup/calibration/external_pair_20261123/Ergebnis.md).
Die Auswertung erzeugte ein Offline-Ergebnis im Workspace.

## Vier Beobachtungsposen erreicht, gemeinsame GUI offen, 23.11.2026

- Abschluss der seriellen UR-Anfahrten: alle vier berechneten Ziele real
  erreicht. Gemeinsame Kamera-GUI seit14:39:53AWST aufROSmini sichtbar;
  alle sechs frischen Livebilder ab14:40:10AWST bestätigt, keine Kamerafehler.
  Sitzung`setup/calibration/six_camera_mobile/20261123_143953_b34a17a2/`,
  Dienst`uwa-camera-capture-six-20261123.service`. Eigener Fensternachweis
  `setup/calibration/mobile_volume_20261123/six-camera-live.png`.
- USB-Anzeige180°, native Messkoordinaten/Rohbilder ungedreht. Noch keine
  neue Intrinsics/Extrinsics oder zwölfstündige Referenz aktiviert. Während
  Live besitzt die GUI ihre Kamera-Leases; Pause/Schließen gibt sie frei.
  Ausführungsnachweis im Zellrepo`work/mobile_board_observation_20261123.md`.

## Warmes natives Einzelbild in der Sechskamera-GUI, 23.11.2026

Die Ethernet-OAK4 liefert Vorschauen und native Fotos während einer
GUI-Sitzung aus derselben 48-MP-Pipeline. Ein Geräte-Trigger fordert ein
neues Bild an. Der Host prüft die SDK-Zeit für den Belichtungsbeginn und
bestätigt das empfangene Vollbild vor dem PNG-Schreiben. Die bisherige
Dateisperre gilt für die gesamte Sitzung.

Zwei echte Auslösungen bei Fokus 107 und 25 ms Belichtung ergaben 0,225 und
0,317 s bis zum Belichtungsbeginn, 0,644 und 0,741 s bis zur Bestätigung am
Host sowie 2,484 und 2,826 s bis zum gespeicherten PNG. Beide Dateien
ließen sich nativ als 8000×6000 dekodieren, die Gerätenummer stimmte und
die Kamerasperre war nach Ende der Sitzung frei. Dies sind Einzelmessungen
der Ethernet-OAK4. [Rohdaten und Prüfergebnis](../../setup/calibration/six_camera_speed_20261123/oak4-2gfcm6te/validation.json)

## Warme native USB-OAK-Aufnahme, 23.11.2026

Der neue Worker `~/uwa-camera/usb_oak_board_stream.py` läuft auf dem N100
während der interaktiven Sechskamera-Sitzung. Er liefert eine verkleinerte
Vorschau und hält den nativen 4056×3040-Stream offen. Auf Klick bestätigt
er die nächste frische Belichtung und sendet das PNG nach ROSmini. Die
eigenständige Aufnahme ohne offene Sitzung nutzt weiter den Einzelbildpfad.

Zwei echte Auslösungen bei Fokus 112 und 29,995 ms Belichtungszeit aus
derselben Sitzung ergaben 0,84 und 0,81 s bis zur Bildbestätigung auf ROSmini
sowie 3,04 und 2,95 s bis zum geschriebenen Bildsatz der USB-OAK. Einmalig
6,42 s vom Start bis zur Vorschau. Die Hashes des lokalen und installierten
Workers stimmten überein. Workerabschluss und freigegebene Kamera-Lease
wurden geprüft. [Messdaten](../../setup/calibration/mobile_volume_20261123/usb-stream-mg8zkgy2/summary.json)

## Erster USB-Aufnahmepfad der gemeinsamen GUI vor dem Dauerbetrieb, 23.11.2026

- Expliziter Folgeauftrag: vorhandene Aufnahme-GUI um die zweite OAK
  ergänzen und nach den seriellen UR-Beobachtungsfahrten öffnen. Im Zellrepo
  sechs Quellen und Profil`config/digitization/six_camera_capture.yaml`.
- Neuer eigener USB-Vorschauworker`tools/usb_oak_board_preview.py`, aufN100
  `~/uwa-camera/`.1280×960/2fps, feste physische USB-ID, Fokus112, gemeinsame
  `.camera.lock`. Geordnetes Ende über stdin`stop`/EOF, keine UR-Befehle,
  keine Firmware-/EEPROM-Schreiboperationen. Der UI-Transport übernimmt native
  Fotos über den vorhandenen`usb_oak_photo.py`-Pfad.
- Echter Übergang Vorschau → Freigabe → native4056×3040-Aufnahme bestanden,
  `setup/calibration/mobile_volume_20261123/usb-gui-check-02/`. Factoryhash
  der nativen Aufnahme unverändert, Kamera zu und Lease frei. Erster Versuch
  scheiterte an der reinen Leseprüfung nach Pipelineende; korrigiert auf
  Leseprüfung vor Ende, Fehlerprotokoll bleibt erhalten.
- Nur die Anzeige rotiert180°. Detektion, Messkoordinaten und native Bilder
  ungedreht. Keine neue Intrinsics/Extrinsics oder OAK4-Sitzung aktiviert.

## Zweite OAK am N100 montiert: Ausrichtung,23.11.2026

- Nutzer hat USB-OAK am zweiten Tisch gegenüber der Ethernet-OAK4 montiert
  und beauftragt Vollbild, Orientierung und anschließende Kalibrierung.
  Präzisiert: beide Tischboards und gemeinsamer Arbeitsraum sollen sichtbar
  sein. Keine Freigabe für Roboterbewegungen daraus ableiten.
- N100 erreichbar unter vorhandenem `uwa-n100-robot-lan`; kein laufender
  Kameranutzer entdeckt. Neuer wiederverwendbarer nativer Fotopfad
  `tools/usb_oak_photo.py` im eigenen N100-Kameraordner, vorhandene Lease.
  Tatsächliche USB-ID18443010314F3B1300/RVC2/IMX378,4056×3040 bestätigt.
- Aufnahme01 um11:38AWST: Autofokusreadback0, stark unscharf. Aufnahme
  `20261123-mounted-native-focus126` um11:39AWST mit bestätigtem126 deutlich
  schärfer; native Datei erneut dekodiert. USB-Link aktuellHIGH/USB2,
  SDK3.12.1/OpenCV5.1.0. Factory-Kalibrierung vor/nach identisch
  (SHA256ff9cf44e179220f19e5fed4af8030e47aa8272c090cb5c14e91fa8ea7ab78412),
  Kamera geschlossen/Lease freigegeben. Kein Firmware-/EEPROM-/UR-Eingriff.
- Beide Dateien unter `setup/n100/ros-camera/captures/` am Arbeitsplatz und
  `~/uwa-camera/results/` auf N100. Autofokusversuch bleibt erhalten; neuer
  Fotopfad nimmt standardmäßig den ausgelesenen Werksfokus statt0. Noch kein
  Optimumbeweis; native Markermuster auch bei126 weich, Standarddetektion0
  pro festem Board. Keine metrische Pose akzeptiert oder aktiviert.
- Ausgangsbild: viel Hintergrund oben, nahes Board unten außerhalb der Sicht.
  Nutzer hat anschließend steiler nach unten ausgerichtet und dafür kopfüber
  montiert (23.11.). Native Fokussuche96/112/128/144/160/176 in der neuen
  Montage gestartet. Rohbilder für Poseberechnung unverändert,180°-Ansicht nur
  als gekennzeichnete Anzeige. OAK4-Referenz bleibt unberührt.
- Gemeinsamer Board-Posebaustein berücksichtigt nun die tatsächliche native
  Profilauflösung statt stets8000×6000. Bestehende OAK4-Rechnung unverändert;
  sechs gezielte Kameratests einschließlich synthetischer USB-4056-Pose PASS.
- Neue Montage12:28–12:29AWST real geprüft: Dataset
  `20261123-remounted-inverted-focus-scan-01`, native Referenz126 plus
 96/112/128/144/160/176, jede Stellung bestätigt. Bei112 deutliche Verbesserung:
  rechtes/fernes Board17Marker/24ChArUco-Ecken, linkes/nahes13Marker/17Ecken;
  bei126 nur2/0Marker. Gleiche Belichtung/ISO/WB ab112 (19993µs/ISO147/3800K);
  Referenz126 und96 liefen noch mit abweichender Automatik. Kein reiner
  Fokusvergleich aller Frames oder globales Fokusoptimum behauptet.
- Kopfüber-Montage ist kein grundsätzlicher Kalibrierungsblocker. Raw-Pixel-
  orientierung erhalten; `right-best-upright-preview.jpg` ist explizit180°
  gedrehte Anzeige von `focus-112.png`, Kennzeichnung in `display-view.json`.
  Die Montageverdrehung muss in eigenen Extrinsics erfasst werden. Keine
  Software-Bildflip-/Stereo-/Werkskalibrieränderung durchgeführt.
- Neue Sicht deutlich besser, nahes Board unten noch angeschnitten. Weitere
  ungefähr5° Neigung nach unten vorgeschlagen; Nutzerentscheidung ausstehend.
  Für Fokus112 liegt noch keine eigens geprüfte Intrinsics-Kalibrierung vor;
  Factory126-K/D nicht als präzise112-Optik übernehmen. Kein Poseprofil aktiviert.
- Kamera nach Suchreihe geschlossen und Lease freigegeben, Factory-Hash vor/
  nach unverändert. Auswertung/Ansichten lokal aufROSmini; N100 nur Aufnahme.
- Nutzer hat erneut nach unten nachgestellt. Kontrollfoto12:36AWST,
  `20261123-remounted-inverted-final-view-01`,4056×3040/Fokus112:
  beide Tischboards jetzt vollständig mit Rand sichtbar. Empfehlung:
  diese Orientierung zunächst beibehalten, keine weitere Verstellung nötig.
  Links und rechts je17Marker/24ChArUco-Ecken. Rechtes Board im bekannten
  Ausschnitt ausgewertet; Vollbilddetektion lieferte zusätzlich eine falsche
  doppelte ID63 auf der getrennten Robotiq-Schachbrettvorlage außerhalb des
  Boards. Diese nicht in eine Kalibrierung übernehmen. ROI-Befund in
  `board-check.json`;180°-Anzeige `upright-preview.jpg`.
  Noch keine neue Fokus112-Intrinsics oder Extrinsics aktiviert. Kamera zu,
  Lease frei und Factory vor/nach identisch laut Aufnahmebericht.

## Library-Programm für12h-Kamerareferenz,20.11.2026

- Nutzer wünscht den Suchdienst als eigenes Library-Programm. Im Zellrepo
  `oak4-camera-calibration-v1` / **OAK4 camera calibration** ergänzt: rechte
  ChArUco-Pose mit passendem Fokusprofil übernehmen und gemeinsame Referenz
  zwölf Stunden ab Aufnahme veröffentlichen. Vorhandene Verbraucher nutzen
  dieselbe `setup/skill_library/carton-camera-session.json` weiter.
- Dienst bleibt Kamera-only; kein intrinsisches Profil neu fitten und keine
  globale Basis-/Kamerakalibrierung überschreiben. Nutzerstart dieses Programms
  veröffentlicht ausdrücklich die zeitgebundene Sitzung. Bedienung/Nachweise
  im Zellrepo docs/camera_library_program.md und HANDOVER.md.
- Neuer Library-Lauf `043a0df2880b41a69d08370275014118` erfolgreich:
  17rechte Marker/1,53px Prüf-RMS. Gemeinsame Referenz gültig20.11.17:50:42
  bis21.11.05:50:42 AWST. Beide Katalogprogramme verwenden denselben Zeitraum;
  Kamera anschließend frei. Beleg `setup/tasks/camera_library_program_20261120/verified.json`.

## ChArUco-Referenz im Kartonprogramm, 20.11.2026

- **Calibrate OAK4** in der Zellbibliothek ruft den vorhandenen Suchmodus
  auf. Das Zellprogramm übernimmt die geprüfte rechte Pose mit passenden
  Intrinsics in eine zwölf Stunden gültige Kamera-Referenz für den
  Kartonablauf. Der Fotomodus erzeugt weiterhin seine eigenen Posepakete.
- Erste Sitzung aus `20261120-123535-charuco-d89f512a`, 17 rechte Marker,
  1,606 px Prüf-RMS bei Fokus 107. Gültig bis 21.11.2026 00:35:55 AWST.
  [Nachweis](../../setup/tasks/carton_camera_session_20261120/report.md)

## ChArUco-Suchmodus, 20.11.2026

- Neuer Nutzerauftrag: aus kleiner Übersicht grobe Boardlage/Abstand/Helligkeit
  bestimmen, danach Fokus und ggf. Belichtung für rechtes/linkes Tischboard
  getrennt optimieren und die besten Bilder zur Kamerapose verwenden.
  Kein Auftrag für Armbewegungen oder Kalibrieraktivierung.
- Implementiert als `oak4_photo.sh capture --mode charuco` mit bestehender
  Kamera-/Transaktions-Lease, SDK-Worker und lokalen Ergebnisordnern. JSON-
  Konfiguration friert zentrale Boarddefinitionen, eigene Fokusprofile und
  übernommene Basis↔Board-Bindungen samt Quellenhash ein.
- Übersicht2000×1500 aus demselben8K-Ausgabestrom; sieben Fokuswerte91–123,
  pro Board −1/0/+1EV (doppelte Zeiten durch100–90000µs-Grenzen entfernen),
  ISO fest. Native Kontrollbilder der zwei besten Übersichtsfokuswerte und
  ggf. eines passenden Intrinsics-Fokus. Metriken je Board-ROI: ChArUco-/Marker-
  anzahl, kontrastnormalisierte Schärfe, helle Pixel/Clipping. Keine globale
  Optimalitätsbehauptung. Fokus/WB/ISO/Zeit in Vorschau und Vollbild bestätigt.
- Beste Bildaufnahme und brauchbare fokusgebundene Poseaufnahme getrennt;
  derzeit eigenes Profil nur bei107. Andere beste Fokuswerte werden nicht
  mit107-K/D metrisch ausgewertet. Rohe Factory-Pose nur als grobe Suchhilfe.
  Posen mit ganzen zurückgehaltenen Markern prüfen; unveränderte übernommene
  Basisbindungen liefern pro passendem Arm T_base_camera als Kandidat.
  Keine gemeinsame Weltpose aus nomineller Tischgeometrie oder automatische
  Registrierung erzeugen. Aktive Referenzen bleiben erhalten.
- Erste reale Suche `photos/20261120-121811-charuco-0366271e/` erfolgreich:
  beide Boards gefunden, native Auswahl beide107, passende Posekandidaten
  vorhanden.21,75s; rechts37,165ms/links18,582ms beiISO100, je24ChArUco-Ecken/
  17Marker; zurückgehaltener RMS1,735/1,027px.
- Wiederholung `121950-charuco-682d3590`21,72s: bildlich rechts107/links103,
  linke Pose korrekt aus separater107-Aufnahme. Grobe Übersichtsabstände zu
  den Boardursprüngen etwa1,53m/2,23m, keine unabhängige Abstandsmessung.
- Untätigen Fotodienst nach ROS-StatusIDLE neu geladen und neuen Trigger
  `/oak4/photo/capture_charuco` vollständig geprüft: `122215-charuco-b38fa2e7`,
  21,93s, visuelle Auswahl beide103, Belichtung rechts44,332ms/links22,166ms.
  Wieder je24Ecken/17Marker. Metrische Poseauswahl beide107, Prüf-RMS
  rechts1,703px/links1,077px. Rohbild bei103 bleibt mit fehlender eigener
  Intrinsics markiert. Der Wechsel103/107 ist eine knappe Bildbewertung,
  kein Nachweis einer physischen Boardbewegung oder globalen Fokusoptimums.
-57Tests/17Subtests PASS. Gespeicherte native Kandidaten und passende K/D/
  Fokus-/ID-/Posebindungen aller drei Läufe offline erneut geprüft. Einzelne
  Marker-IDs von Fit und Gegencheck disjunkt. Vier basisbezogene Kameraposen
  und relativer Zweiboard-Kandidat exportiert; nichts aktiviert.
  Prüfskript/JSON/Vergleich `setup/oak4/charuco_validation_20261120/`.
  `.capture.lock` nach Abschluss unabhängig erworben, Kamera12:23:35+08:00
  frei bestätigt. Keine Arm-/Greiferbefehle, keine Firmware-/EEPROMänderung.

## Karton-Weblauf am Kamerabezug abgebrochen, 20.11.2026

- Native Standardaufnahme `20261120-114332-standard-5eaef2a5` mit Fokus 107.
  Das teilweise sichtbare rechte Tischboard lieferte 16 Ecken. Die vollständige
  Kamerareferenz vom 19.11. lag bei 3,988 px RMS und 5,377 px Maximalfehler
  über der laufenden Prüfung von <2 und <4 px. Karton-Textursuche wurde nicht
  erreicht.
- Gegenüber der Aufnahme vom 19.11. um 18:31 verschoben sich die gemeinsamen
  Markerecken beider Boards etwa 3,5 bis 3,8 px nach rechts. Der Vergleich
  zeigt eine gemeinsame Änderung im Bild, deren physische Ursache offen ist.
  Aktuelle vollständige Kameraregistrierung setzt mindestens 48 sichtbare
  Ecken des rechten Boards voraus. Rohlog `setup/tasks/carton_board_reference_20261120/`.
- Auf Nutzerfrage zu Temperatur. Bei fx 5832 px und Znäherung 1,334 m
  entsprechen 3,54 px horizontal rund 0,035 Grad Winkel oder 0,81 mm
  Querbewegung, abhängig vom angenommenen Modell. Die Bilder enthalten
  keine Temperaturmessung. `white_balance_K` ist die Lichtfarbe. Eine
  modellierte reine Absenkung um 0,47 mm verursacht am rechten Board ca.
  −0,02 px horizontal und −1,08 px vertikal. Ein kleiner Kippwinkel bleibt
  geometrisch plausibel. Thermische Ursache ist offen.
- Die aus früheren gemeinsamen Aufnahmen bestimmte Position des linken
  Boards reicht für einen automatischen Ersatzbezug zurzeit nicht aus.
  Der beste unabhängige Gegencheck am rechten Board ergab 2,84 px RMS und
  5,52 px Maximalfehler. Für eine robustere Registrierung dauerhaft gut
  verteilte rechte Markerecken außerhalb der Kartonüberdeckung sichtbar
  halten. Archivnachweis `setup/tasks/carton_board_reference_20261120/two-board-diagnostic.json`.

## Neue Kartonpose19.11.2026, Hardwarepause

- Standardfoto13:24:16/Fokus107: `setup/oak4/photos/20261119-132416-standard-a0bac111/`.
  Karton vorgerückt/gedreht, rechtes Board nur noch4Marker sichtbar. Bestehender
  vollständiger Kamerabezug auf aktuellen16Ecken bestätigt:1,771pxRMS.
- Neue Objektregistrierung im Zellrepo erfolgreich, drei aktuelle unterstützte
  Bildfits: interne2,866mm/0,682°, keine absolute Genauigkeitsbehauptung.
  Vorschau `setup/tasks/carton_new_pose_20261119/pose-preview.jpg`.
- Keine globale Kamera-/Basisprofiländerung, Fokus bleibt107. Nutzer stoppt
  Roboter und erlaubt nur Vorbereitung bis Start. Keine Arm-/Greiferziele
  für neuen Ort gesendet. Aktuelle Bedienung im Zell-HANDOVER.


## Abschluss Kartonwiederholung auf N100,19.11.2026

- Aktuelle Eintrittsprüfung12:56:19 und12:59:51 mit Fokus107, Standardmodus;
  beide offenen Backenpaare an kurzen Wänden visuell geprüft. Abschlussfoto
  `setup/oak4/photos/20261119-130116-standard-651f9a50/`:
  beide Greifer geschlossen, Karton auf Tisch. Vorschau/Nahbild im Workspace
  `setup/tasks/carton_cycle_n100_20261119/final-{preview,jaws}.jpg`.
- N100-Griffabschluss PASS, beideOBJ2/statischerEndhalt, abschließend alle4
  ProgrammeRUNNING/normal/stationär. NurHOLD der gemeinsamenObjektgruppe;
  aktuelleBediengrenzen imZell-HANDOVER. VorherigerRR-STOPuntenhistorisch.
- Keine Kamera-/Basisregistrierung global geändert, Fokus107 bestehen gelassen.
  Keine neue Wristzentrier- oder absolute Genauigkeitsqualifikation.


## Rechter Kartongriff19.11.: aktuelle Standardfotos

- Nutzer setzt realen Kartonauftrag fort. Bestehender Fotodienst/Fokus107:
 10:30:39 neue Registrierung mit68Boardecken/1,562px,44/47/27Textur-Inlier,
  Supportfit3,201/3,115/3,107px. Direkter rechter Boardbezug, feste Basisbindungen
  unverändert. Interne Streuung0,319mm/0,060°, kein Absolutgenauigkeitsnachweis.
- Weitere statische Fotos10:47:38 (hoch/offen),10:50:29 (beide offen eingefahren),
 10:52:24 (beide geschlossen/OBJ2). Letztes Foto
  `setup/oak4/photos/20261119-105224-standard-949b772a/`; Vorschau/Nahbild
  `setup/tasks/carton_grasp_20261119/grasp-{preview,jaws}.jpg`.
- Während Schließen RR-Programm durch vorhandenen Ruhewächter gestoppt; alle4
  Arme anschließend gehalten/stationär, Karton weiter auf Tisch. Keine Kamera-
  oder Basisprofiländerung/kein Fokusrestore. Keine neue Wristzentrierung.
  Weitere Arm-/Greifaktionen ausschließlich nach aktuellem Zell-HANDOVER;
  Kontaktzustand nurHOLD, keine automatische Programmerholung/Öffnung.

## Kartongriff: aktueller Boardbezug und Offline-Abschluss18.11.

- Letztes aktuelles Standardfoto17:32:31/Fokus107 über vorhandenen Fotopfad:
  `setup/oak4/photos/20261118-173231-standard-7c98a0ff/`. Keine globale Kamera-
  oder Basisprofiländerung. OAK/Pose2Baseline-Kette war um3–4cm widersprüchlich;
  neuer Taskbezug verwendet direkt das aktuell sichtbare feste rechte Board
  und die vom Nutzer fest übernommenen Basis↔Board-Transformationen.
-68Markerecken/1,394px. Drei Karton-Texturhypothesen28/30/26Inlier. Die sichtbare
  Tischauflage wird explizit als Supportprior geschätzt; Prüf-RMS3,331/3,385/
  2,950px innerhalb unveränderter Registrierungsschwellen. Positionsstreuung
  etwa0,370mm ist interne Konsistenz, keine absolute Genauigkeitsqualifikation.
- Wiederverwendbarer rein offline Bildbaustein im Zellrepo:
  `tools/register_carton_from_oak.py`, native Metadaten/Fokus/Optik geprüft,
  keine Gerätekommandos. Reproduktionsdaten `setup/tasks/carton_grasp_20261118_offline_finish/registration-v2/`.
- Nutzer hat realen Griffversuch heute beendet und auf19.11. verschoben;
  Software offline vorbereitet. Nach Stopp keine weiteren Foto-/Kamerazugriffe.
  Kein Schließen/Hub ausgeführt. Aktuelle Zellübergabe und normaler Ablauf in
  `docs/carton_supported_grasp.md` im Zellrepo; kein automatischer Morgenstart.


> Ergebnisarchiv18.11.: ältere OAK-Aufnahmen/Tests und HDR-Vorschauen sind
> auf beiden N100-Daten-SSDs archiviert und SHA256-geprüft. Vorschau/Suche
> über **UWA Archiv (N100)** / http://127.0.0.1:8767; Ordner gezielt über
> setup/archive_n100/archive.py zurückholen. Ursprüngliche Workspace-Pfade
> bleiben als Metadaten erhalten, ausgelagerte Ordner tragen einen Hinweis.
> Aktuelle Aufnahmen/Kalibrierungen und sämtliche Kameradienste erhalten;
> neue Aufnahmen weiterhin im üblichen lokalen setup/oak4/-Pfad. Gesamtstand
> und Prüfnachweise im Workspace-HANDOVER und setup/archive_n100/.

## Kartongriff: widersprüchliche Posen neu prüfen, 2026-11-18

- Freigegebener Zellauftrag nutzt16:40:19 ein weiteres Standardfoto/Fokus107
  über bestehenden Fotodienst, Kamera danach geschlossen. Aufnahme
  `setup/oak4/photos/20261118-164019-standard-23042f4e/`.
- Neue CPU-Texturpose mit unverändertem Fokus107-K/D:29Inlier/2,938px.
  Die109mm/7,71° sind eine Differenz zweier Schätzungen, keine nachgewiesene
  Kartonbewegung. Nutzer bestätigt: Karton zwischen Wristaufnahmen unverändert.
  Frühere kausale Zuordnung zur Kartonbewegung zurückgenommen. Beobachtung ist keine
  absolute Genauigkeitsqualifikation oder Manipulationsfreigabe. Keine
  globale Kamera-/Basisprofiländerung. Wrist-Stereopaar deshalb verworfen,
  keine Fingerbefehle/kein Greifen/Hub, alle Arme gehalten.
- Zellstand `work/carton-contact-grasp-20261118.md`, Rohpose im Workspace
  `setup/tasks/carton_grasp_20261118_scene02/`.
- Nach Nutzerkorrektur weiteres Standardfoto16:50:12/Fokus107 über bestehenden
  Fotodienst, Kamera anschließend frei. Aktuelle Texturpose27Inlier/3,051px,
  Schätzdifferenz zur16:40-Aufnahme0,506mm/0,438°; interne Wiederholbarkeit,
  kein Absolutnachweis. Neue Pose/Bildoverlay/Basisbindung unter
  `setup/tasks/carton_grasp_20261118_scene03/`. Keine globale Profiländerung.
  Beide hohen Vor-Greifziele neu geometrisch geprüft; tatsächliche Fahrvorprüfung
  scheitert vor jedem Ziel am bestehenden Hardware-Frischewächter. Kein Griff.

## Separate USB-OAK am N100: eingerichtet und getestet,2026-11-18

- Nutzer beauftragt ROS und Installation/Test der USB-Luxonis-Kamera am
  N100/miniminiPC. Von Ethernet-OAK4 getrennt behandeln. Ubuntu26.04.1/
  Kernel7.0.0-43-generic. USB-OAK-D Pro AF/RVC2, ID18443010314F3B1300,
  DM9098/R6M2E6, IMX378-AF +2×OV9282; aktiver Betrieb USB3/SUPER/5000M.
  Keine OAK4- oder Roboterdienste für diesen Auftrag angesprochen.
- ROS2Lyrical-Desktop und offizieller depthai-ros-Treiber3.4.0 installiert;
  bestehende Regel60-luxonis-oak.rules wiederverwendet. SDK3.12.1 in eigener
  N100-Venv `~/uwa-camera/.venv`, getrennt von ROS-Systembibliotheken.
- Neues Werkzeug `tools/usb_oak_check.py`: nur USB/RVC2, genau ein gewähltes
  Gerät, eigener flock, begrenzte Dauer; RGB und verfügbare Mono-/Stereo-
  tiefe, Sequenz-/Zeitprüfung, Bericht und letzteFrames. Factorykalibrierung
  nur lesen/vorher-nachher hashen. Kein Flash/EEPROM-Schreiben/IR-Leistungs-
  befehl. Realer15s-Recheck: je149Frames RGB640×480, links/rechts/Tiefe640×400,
  etwa10fps ohneSequenzlücken; Factory-Hashgleich, Gerätgeschlossen.
  ErsterTest scheiterte nur an ReadCalibration nach Pipeline-Kontextende;
  Abfrage vor Schließen verlegt, Fehlbericht erhalten. RGB zeigt fast glatte
  Wand; IR aus, ca15% gültige Tiefe, keine Genauigkeits-/Qualitätsfreigabe.
  Testdomain65/LOCALHOST. Gesamtstand im Workspace-HANDOVER, Artefakte unter
  `setup/n100/ros-camera/`; Ergebnisse auf N100 `~/uwa-camera/results/`.
- Neues `tools/usb_oak_ros_check.py`: begrenzter Image/CameraInfo-Empfänger,
  Payload-/Zeit-/K-Prüfung; Lyrical-interne /_buf_-Transportthemen auslassen
  (sonst rekursive Abonnements). ROS-Pub/Sub separat PASS; echter Treiber
  liefert RGB/Mono/Tiefe, steigende Zeiten und CameraInfo PASS. Gemessen am
  Python-Prüfer ca7,4fpsRGB,6–8fpsMono,4,7fpsTiefe/15s; kein Maximaltest.
  ROS-Tiefe auf RGB640×480 ausgerichtet. AutoCalibration OFF/IR aus.
  N100-Start `bash ~/uwa-camera/start-oak-ros.sh`, exakte USB-ID/eigenerflock,
  Ctrl+C gibt Kamera frei; kein Autostart. README dort erklärt Bildanzeige.

## Kartonerkennung und reale Vor-Greifpose,2026-11-18

- ImZellauftragfrischesStandardfotoFokus107um14:55:32aufgenommen; späterRF-
  Kontrollfoto15:17:49undAbschlussfotoüberdenselbenFotopfad. Keinekonkurrierende
  Kamera-Appaktiv; Kameradanachgeschlossen. BestehendeOptik-/Poseprofileglobal
  unverändert, aktueller107-KandidatimTaskexplizitverwendet.
- Texturregistrierung imvisuellgewähltenKartonausschnitt25Inlier/2,729px,
  GesamtbildvorversucheLOSTerhalten. AnschließendbeiderechtenURsrealinVor-
  Greifposegefahren; all4abschließendgehalten/stationär,keineFinger-/Griff-/
  Hubaktion. DiesisteinseparaterausdrücklichfreigegebenerZellauftrag,
  keineallgemeineArmfreigabedurchKamerafotos. GesamtquelleimWorkspace
  setup/tasks/carton_pregrasp_20261118_completed/, aktuelleZellübergabegepflegt.

## Fokus für beide festen Tischboards geprüft, 2026-11-18

- Nutzer wünscht vorderes und hinteres festes Board gemeinsam im Fokus.
  Eigene Fünfkamera-GUI geordnet geschlossen; vorhandenen Standard-Fotopfad
  für vier native8000×6000-Aufnahmen bei100/107/112/116 genutzt. Fokuswerte
  in Frame-Metadaten bestätigt, Kamera unverändert montiert. An denselben
  statischen Bildregionen ist107 bei beiden Boards visuell und anhand einer
  kontrastnormalisierten Schärfemetrik am besten. Ecken hinten/vorne:
  100=9/18,107=24/24,112=19/24,116=0/21. AE/ISO leicht unterschiedlich;
  kein Nachweis global optimalen Fokus oder absoluter Kalibriergenauigkeit.
- Daten/vergleichende Ausschnitte im Zellaufnahmeordner
  setup/calibration/oak_capture_proposal_20261118/focus_both_static/;
  Originale setup/oak4/photos/20261118-140506-standard-9c7d3b43 und
  140546-standard-81f5bdb4/140559-standard-ab964c3e/140611-standard-faa89f5f.
  Fünfkamera-GUI wieder mit107 gestartet, aktives datensatzlokales Profil
  acquisition_active.yaml. Keine EEPROM-/Intrinsics-/Extrinsicsänderung,
  keine Roboterkommandos. Matching-Fokus-Intrinsics weiterhin zu validieren.

## HDR beschleunigt und real geprüft, 2026-11-18

- Nutzer beauftragt ausdrücklich eine auf Geschwindigkeit optimierte Umsetzung;
  bisheriges Feedback: HDR gefällt. Volle8000×6000, Originalstufen, zwei Frames
  je Stufe und bestehende Mertens-Gewichte erhalten; keine Auflösungsreduktion.
- HDR misst AE/WB über320×240-ImageManip desselben nativen ISP-Outputs.
  Fester Fokus: mindestens2s Einlauf und fünf stabile Metadatenframes
  (EV-Spanne<0,05/WB-Spanne≤30K, Fokus gleich); Autofokus mindestens5s.
  Controls pro Stufe an zwei aufeinanderfolgenden Metadatenframes bestätigen;
  danach jedes echte Vollbild prüfen. Wartepfade begrenzt, keine ungeprüfte
  Übernahme. Zeitlimits/Lease, feste ISO/Fokus/WB und native Größenprüfung bleiben.
- Ein Kamera-Output für8K erforderlich: erster Versuch mit zweitem Camera-
  Output lieferte keine Metadaten und brach kontrolliert ab (110520/110558).
  Nach offiziellem Luxonis-8K-Beispiel auf ImageManip am gemeinsamen Full-Output
  korrigiert. Fehlversuche mit success=false erhalten, kein Firmware-/Reset-Eingriff.
  Quelle https://docs.luxonis.com/software-v3/depthai/examples/camera/camera_still_max_res .
- Drei gemittelte Stufen bleiben im RAM; Kamera vor CPU-Verarbeitung schließen,
  Archive mit zwei Schreibern parallel zur unveränderten Zweithread-Fusion als
  verlustfreie PNGs/Kompressionsstufe1 sichern. Kein erneutes PNG-Einlesen.
  Jede Archiv-Future muss erfolgreich sein, bevor result.json akzeptiert wird.
  PNGs können größer sein; Pixelwerte bleiben erhalten. `hdr_timing_s` erfasst
  Acquisition, Kamerasitzung, Fusion, PNG-Zeiten und Wallclock. Parallele PNG-
  Zeiten nicht zur Wallclock addieren. Kamera-Lease bleibt bis Ergebnis fertig.
- Tagesaktueller alter Referenzlauf ISO400/Fokus107/2Frames je Stufe:
  `photos/20261118-110326-hdr-083021ff/`,36,181s. Finaler schneller Pfad:
  `110757-hdr-44f300fd`19,307s und `110853-hdr-37c99426`18,468s.
  Im letzten Lauf Kamera9,056s, davon Einlauf2,077s und je Stufe etwa2s;
  danach Fusion7,583s/finales PNG1,825s. Vorläufiger Lauf mit1,5s-Mindest-
  einlauf17,559s; durch das stabilere2s-/Fünfframe-Fenster ersetzt.
- 50 Tests/17 Subtests PASS. Neue Tests: Übergangs-/Duplikatmetadaten,
  Timeout, Verwerfen unbestätigter Vollbilder vor Mittelung, Pflichtarchive
  trotz fertiger Fusion und Verarbeitung vorhandener Arrays ohne PNG-Reread.
  Native Offlineprüfung/Pixelvergleich und Kamera-Freigabenachweis unter
  `setup/oak4/hdr_speed_20261118/`; Details validation.json/validate.py.
  Alle zwölf PNGs aus Referenz und beiden finalen schnellen Läufen erneut als
  native48MP dekodiert. Gespeichertes HDR stimmt pixelgenau mit erneuter
  ursprünglicher Mertens-Fusion derselben archivierten Stufen im SDK-OpenCV5
  überein. Erste Offlineprüfung mit System-OpenCV4.10 zeigte Versionsunterschiede;
  danach im tatsächlichen SDK-OpenCV5 korrekt bestanden. Künftige Metadaten
  enthalten die OpenCV-Version; Validator verlangt diese passende Laufzeit.
  Freie Kamera-Lease unabhängig geprüft (camera-release.json).
  Keine Roboterbewegungen oder Kalibrier-/Firmwareänderungen. Der vorhandene
  Dienst startet den SDK-Worker aus dem Quellstand, kein Neustart nötig.

## Optionaler HDR-Fotomodus, 2026-11-17

- Nutzerfeedback nach Realvergleich: HDR gefällt; Nutzer fragt nach Ursache der
  langen Laufzeit. Keine zusätzliche Geschwindigkeitsanforderung/Zielzeit oder
  Freigabe für Auflösungsreduktion daraus ableiten. Analyse des vorhandenen
  ISO400-/6Frame-Auftrags:41,07s Gesamtzeit, tatsächliche summierte Belichtungs-
  zeit nur0,190312s. Regulärer Erfolgsweg enthält11,3s feste Sleeps (5s Einlauf,
  1,5s Optiksperre, dreimal1,5s Belichtungswechsel,0,3s Abschluss).
  Zwischen erstem/letztem HDR-Frame13,00058s Gerätezeit, darin auch Übertragung,
  Mittelung, PNG-Speicherung und Wartezeiten zwischen Stufen; diese Zeiten
  nicht additiv doppelt zählen. Drei Stufen-PNGs werden vor der Fusion auf
  Platte geschrieben und danach erneut dekodiert; Kamera-/Pipelineaufbau,
  48MP-Verarbeitung, Mertens und finales PNG kommen hinzu. Einzelphasen nicht
  separat gemessen. Beschleunigungspotenzial: Readback-basiertes Warten und
  weniger serielle PNG-Zwischenschritte, bei gleicher Auflösung/Originalerhalt.

- Reale Fortsetzung auf ausdrückliche Nutzerfreigabe für kurze Aufnahmen und
  anschließende Freigabe der Kamera: alte Fünfkamera-Vorschau hielt die Lease.
  Über ihren regulären `Pause live view`-Knopf pausiert (Atspi-Bedienung);
  tatsächliches Schließen/Sperrfreigabe abgewartet. GUI bleibt geöffnet und
  pausiert, keine Roboterbewegung ausgelöst.
- Drei reale Aufträge erfolgreich: `20261117-173451-hdr-a4552d0c` mit ISO100/
  drei Frames/5625–22500–90000µs (37,66s); `20261117-173538-compare-c45d8cc8`
  mit Standard plus acht HQ-Frames bei ISO100/72500µs (23,46s);
  `20261117-173652-hdr-d0c5805e` mit ISO400/zwei Frames je Stufe/
  4531–18125–72500µs (41,07s). Fokus107 in allen Frames; WB je Auftrag fest.
  ISO400-EV-Abstände −2,00008/0/+2, eindeutige steigende Sequenzen/Gerätezeiten.
  Alle elf gespeicherten PNGs erneut vollständig als8000×6000 dekodiert.
- ISO100-Reihe liegt wegen Zeitgrenze mit Basis−1,708EV unter der Automatik,
  daher sichtbar dunkel. ISO400-Reihe vollständig um die Automatik zentriert,
  `exposure_limited=false`. Visuell weniger helle Tischreflexe, Schatten weiter
  sichtbar verrauscht; HQ wirkt dort sauberer. Kein pauschaler Bildgewinn,
  keine Messung kalibrierten Dynamikumfangs/Geometrie-/Rauschgenauigkeit.
  Einzelaufträge sind zeitlich getrennt, kein synchroner Vergleich.
- Reale Nachweise und Vergleichsbilder imWorkspace:
  `setup/oak4/hdr_validation_20261117/{real-validation.json,real-comparison.jpg,
  real-crops-native.jpg,validate_real.py}`. Deskriptiv: Anteil Luma≥250
  HQ0,330% / HDR4000,046%; schwarze Pixel können echte dunkle Objekte sein.
  `camera-release.json`: Sperre am17.11.17:38:11+08:00 unabhängig erworben;
  GUI meldet PAUSED/OAK released. Eigene Worker beendet, Kamera freigegeben.
  Frühere Aussagen unten „noch ungeprüft“ sind durch diese Fortsetzung überholt.

- Nutzer fragt nach Erweiterung des guten HQ-Fotodienstes um unterschiedliche
  Belichtungen statt ausschließlich identischer Mittelungsframes.
- Implementiert als zusätzlicher Modus `capture --mode hdr`; bisheriger
  HQ-Default bleibt. Drei native 8000×6000-Stufen −2/0/+2 EV, standardmäßig
  ISO100 und ein Frame je Stufe; optional 1–8 Frames je Stufe mitteln.
  Fokus/WB fest, tatsächliche Einstellungen prüfen. Basis 400–22500µs,
  damit die gesamte Reihe im Bereich 100–90000µs bleibt. Referenzabweichung
  und tatsächliche EV-Abstände dokumentiert.
- Originalstufen/Metadaten erhalten, danach Kamera schließen und mit OpenCV
  Mertens zu `hdr.png` fusionieren. ISP8Bit, kein RAW-/radiometrisches HDR,
  keine Ausrichtung/Geisterbildkorrektur. Keine Roboteraktion oder Firmware-/
  Kalibrieränderung.
- 45 Tests/17 Subtests unter System-Python/pytest PASS. Native synthetische
  48MP-Fusion PASS: 11,80s, 5169064KiB Spitzen-RSS, Strukturkontrast dunkel5/
  hell27 Graustufen. Beleg `setup/oak4/hdr_validation_20261117/native-fusion.json`,
  keine Realbilder. Gesamt-unittest-Aufruf im SDK-Venv zunächst wegen fehlender
  pytest/yaml gescheitert; korrekte System-Python-Tests anschließend vollständig
  bestanden. Keine Pakete geändert.
- Erster Versuch mit Fokus107 vor der obigen Fortsetzung an bestehender
  `.capture.lock` korrekt abgewiesen; andere Kameranutzer damals erhalten.
  Fokus107 bleibt vorläufiger Montagewert, keine Intrinsics-Freigabe.
- CLI sofort verfügbar. Untätigen ROS-Fotodienst nach bestätigtem Status IDLE
  neu geladen; `/oak4/photo/capture_hdr` in der Dienstliste bestätigt.
  Anleitung OAK4_PHOTOS.md. Dienst nicht während eines Auftrags neu starten;
  keine fremde Vorschau für HDR unterbrechen.

## Neumontage bestätigt, Sicht und Fokus geprüft, 2026-11-17

- Nutzer bestätigt neue Montage. Der zuletzt stärker nach unten gerichtete
  Ausschnitt zeigt beide Tische und den zentralen Arbeitsbereich mit mehr Rand
  unten; diese Montage vorerst beibehalten. Keine Höhe vermessen.
- Native8K-Standardbilder:151025/Fokus116 rechts13/links0Ecken;
 151245/Autofokusreadback107 rechts24/links15;151413/fest100 rechts19/links8.
  Zusätzlich geänderter Ausschnitt zwischen116/107 verhindert reine
  Ursachenzuordnung zum Fokus.107 vorläufig brauchbarer als100, kein Optimumbeweis.
- Zell-GUI nutzt nun fest107 im datensatzlokalen Aufnahmeprofil; globale
  Optikprofile bleiben erhalten. Factory-K/D bei116 nicht ungeprüft auf107
  übertragen. Neue Sitzung kennzeichnet Registrierung als historisch und
  Intrinsics bei107 als unvalidiert. Keine Kalibrieraktivierung/Armfahrt.
- Artefakte setup/calibration/oak_recalibration_20261117/remounted/ imWorkspace;
  Quellen unter photos/20261117-{151025-standard-6bc0b63c,
  151245-standard-15690ce1,151413-standard-f8e7dbe9}/.

## Aktuelle Montage-/Sichtprüfung und Fünfkamera-GUI,2026-11-17

- ErneuterNutzerauftrag: vermuteteStativbewegung, zuerstaktuellePosebeurteilen,
  dannZell-Aufnahmestellungen/Fünfkamera-GUI. AktuellesStandardfoto14:04:
  photos/20261117-140400-standard-f9d95b9e/,8000×6000, tatsächlicherFokus116,
  ISO257/25000µs. Rechts24/24Ecken, links0/24; Übersichtgut, fernesBoardunscharf.
- Empfehlung höher(max2mStativ), steilerzurMittebeiderTische, Fokusdanachprüfen.
  PhysischeÄnderung/Rückmeldungausstehend, keine6D-NeukalibrierungoderAktivierung.
- ZelleöffnetverbesserteKamera-only-GUI mit5Feeds undeigenerOAK-Lease:
  uwa-oak-recalibration-view-20261117.service. KeinekonkurrierendenSDK-Aufnahmen
  starten; fürweitereNativechecksVorschaugeordnetpausieren. BewährteEinstellungen
  via keep-camera-settings erhalten. UI-/Detektionsbelege imWorkspace unter
  setup/calibration/oak_recalibration_20261117/. KeineUR-Bewegung in diesemSchritt.

## OAK-Zellbezug neu prüfen / mobiles Board,2026-11-17

- Kartonrealtest imZellprojekt: ersteunbeladeneRF-Anfahrt erreichtGelenkziel,
  FotoabgleichzeigtVersatz. Nutzer: OAK/Stativseit12.11.möglicherweisebewegt,
  Boards/Tischeeherunverändert; bietetNeukalibrierungan. KeinbestätigterUmbau.
- FrischesHQ13:33/Fokus116/8Frames unterphotos/20261117-133312-hq-e718fc74/;
  rechts24Ecken, Prüf-RMS2,098px, links0Ecken. Kamera danachgeschlossen.
  DreiAufträge11:40/13:02/13:33 ergeben0,599mm/0,0271°maxAbweichungzumMittel,
  nurstatischeWiederholbarkeit.1px-Kriteriumnichtbestanden, keineKalibrierung
  aktiviert. KandidatimWorkspace setup/tasks/carton_oak_reregistration_20261117_01/.
- Mobiles38mm-Brettverfügbar; unabhängigeOAK/RF-Bildreihevorbereitet. Eigene
  Kamera-only-App läuftmitOAK-Livepreview/Lease, Dienst
  uwa-carton-oak-registration-view-20261117; fürneueAufnahmendieseAnsichtnutzen
  oderPreviewgeordnetpausieren. KeineparallelkonkurrierendeSDK-Sitzungstarten.
- Nutzerwunsch:GuteKameraeinstellungendürfenbestehenbleiben, keinroutinemäßiges
  vollständigesZurückstellen. Fokus/IntrinsicsbindungundLeaseweiterbeachten.
  Zell-Appbietet `--keep-camera-settings`; nativeFormat-/Dienstfunktionerhalten.

## Karton wieder am Platz,2026-11-17

- Nutzer erlaubt imKartontest selbständigeOAK-Szenenchecks undbestätigtKarton
  wiederanvorigemPlatz. BestehenderFotodienst/Lease, nativeStandardaufnahme
  8000×6000/Fokus116 um10:31:25+08:00, photos/20261117-103125-standard-abdf393d/.
  Kartonvisuellbestätigt; Kameraanschließendgeschlossen, keineSDK-/Firmware-
  oderKalibrieränderung undkeineUR-BewegungdurchdiesenCheck.
- Zell-TexturePoseoffline:69Inlier/2,458pxRMS; kamerabezogeneEinzelbildpose,
  keineabsoluteGenauigkeit/Manipulationsfreigabe. VorläufigerZelltransform
  ergibt1,43degNeigung, keinneuer6D-Kalibriernachweis. ArtefakteimWorkspace
  setup/tasks/carton_hardware_preparation_20261117_01/oak-localization/.

## Neuer Tischboardversuch und expliziter Abstands-Fallback, 2026-11-17

- Nutzer hatKistezurSeitegestellt undbeauftragtneuesFoto; fallsnichtauswertbar,
 99,1cmBasisabstandausdrücklichverwenden. NativeStandardaufnahmeFokus116 unter
  photos/20261117-101007-standard-37a99717/erfolgreich, Kameradanachgeschlossen.
  Rechts24Ecken/2,050pxPrüf-RMS, links0Ecken/0Marker. KeineaktuelleZweiboardpose.
- ZellprojektübernimmtNutzer-Fallback99,1cmalsvorläufigenskalarenAbstand,
  keine6D-OAK-/Basiskalibrierung. Dort anschließendseparatautorisierteArme/
  Greifergetestet; FotoauftragalleinalserteiltkeineArmfreigabe. Nachweis
  Zellrepo docs/hardware_commissioning_2026-11-17.md.

## Tischboard-/Basisabgleich, 2026-11-16

- Nutzerauftrag im Zellprojekt: hintere Montagezentren laut Zollstock100cm,
  offeneGreifer ungefähr20cmSpalt; beideTischboards zur relativenVermessung
  verwenden. Keine Roboter-/Dienst-/Firmware-/Kalibrieraktion durch diesen Check.
- Bestehende Foto-Lease: Standard154654 undHQ154841/8Frames/Fokus116,
  native8000×6000, Kamera nachher geschlossen. LinkesfernesBoard visuellunscharf,
  nur1Marker/0Ecken; rechts24Ecken,8ausgeschlossenePrüfecken1,835/1,924pxRMS.
  Keine heutigeZweiboardpose/Genauigkeitsfreigabe. FactoryK/Rational14 erhalten.
- Historische12.11.-Boardposen plus akzeptierteRear-Basis-Board-Fits ergeben
 99,115cm, nurPlausibilitätscheck (alterFokusnichtprotokolliert). Keine Welt-
  oderBasisanker übernommen. Nachweis Zellrepo
  docs/rear_base_spacing_review_2026-11-16.md undWorkspace
  setup/research/four-arm-model-distance-review/board-base-review.json.

## Mobile Referenzserie und realer Karton-GPU-Test, 2026-11-16

- Nutzer bestätigt mobiles38mm-Brett und Bereitschaft je Aufnahme. Fünf
  Aufträge à8Paaren; drei mobile Ansichten auswertbar, zwei wegen Blick/
  Bildrand unzureichend erhalten. Kein UR-/Dienst-/Firmwareeingriff.
- Z-Zentren ausRGB0,922/1,152/1,330m; maxPrüf-RMS0,452px. Nominale SDK-Z-
  Abweichungen+13,15/+16,08/+2,51mm. Benutzermaß5Felder191 statt190mm getrennt
  als isotrope Sensitivitätsannahme gerechnet, keine Definition geändert.
- Rechenbeispiel+8,10/+10,10/−4,44mm zeigt keine belastbare Pauschalkorrektur.
  Ursachen aus gekoppelten Ansichts-/Abstands-/Ortsänderungen nicht isoliert;
  Nahansicht nur42,6% gültig im Muster. Vergleich und Quellenhashes unter
  setup/oak4/rgbd/validation_20261116/, Details OAK4_RGBD.md.
-38Tests/9Subtests PASS, mobileIDs75–91/38mm von TischIDs50–66/40mm getrennt.
- Nutzer stellt danach bekannten Karton bereit; Aufnahme111619-rgbd-5a8d0ae9.
  Erster statischer GPU-Replay mit manuellem Umriss und vorhandenem Mesh visuell
  plausibel,1,62s/18,8ms Kernzeiten. Arbeitsbilder640×480 aus1280×960 mit
  Faktor0,5 und passender Pixelzentrum-K, Originaldaten unverändert.
  Quelle/Nachweise im Zellrepo docs/foundationpose_titanpc.md; keine Messfreigabe.
- Eigene Kamera-/GPU-Jobs beendet, Kamera-Lease frei; keine globale Aktivierung.

## RGB-D-Boardprüfung: gute Bildkonsistenz, Tiefenabweichung offen, 2026-11-16

- Nutzer erlaubt Fortsetzung/bietet Karton neben aktuellem Roboter an. Zuerst
  acht gespeicherte RGB-D-Paare offline geprüft, keine neue Aufnahme/UR-Aktion.
- Neuer wiederverwendbarer Offlineprüfer oak4_rgbd_board_check.py: fixes SDK-K,
 40mm-Board IDs50–66,16Fit-/8ausgeschlossene Prüfecken. Alle8Bilder24Ecken,
  maximales Prüf-RMS0,3222px,1px-Kriterium bestanden; keine Vollkalibrierung.
- Boardinneres median95,27% gültige Tiefe. SDK-Z gegenüber RGB-Boardebene
  median+11,05mm; Tiefenebenenwinkel median1,11°. Keine unabhängige absolute
  Genauigkeit und keine Blindkorrektur der Tiefenwerte oder Werkskalibrierung.
- Nutzer-Linealmessung: fünf Felder200mm, Genauigkeit nur nach Lineal,
  nicht kalibriert. Gesondert im Datensatz als operator-reference.json erhalten.
- Nachweise unter rgbd/20261116-102913-rgbd-fa320e7a/board-check-v1/;
 36Tests/9Subtests PASS. Vorgehen/Interpretation in OAK4_RGBD.md ergänzt.
- Für Ursache/Genauigkeit weitere Entfernungen/Neigungen eines separaten
  mobilen38mm-Boards vorgeschlagen, dessen Verfügbarkeit beim Nutzer gefragt.
  Tischboards/OAK nicht verschieben; noch keine neue Kalibrierung freigegeben.

## Erste gemeinsame RGB-D-Aufnahme, 2026-11-16

- Nutzer beauftragt ersten FoundationPose-Eingabeschritt; aktuell studentischer
  Roboter statt Karton am Aufnahmeort. Aufnahme benötigt noch kein Objektmesh.
- Neuer Modus `oak4_photo.sh capture --mode rgbd` im bestehenden Transaktions-
  pfad: isolierter SDK-Worker, vorhandene Lease, RVC4 ImageAlign+Sync, entzerrtes
  RGB und RGB-ausgerichtete Tiefe. Keine fremden Kamera-/UR-Dienste gesteuert.
- NativeStereo1280×800, gemeinsames Ausgabe-Gitter1280×960/10fps, Fokus116,
  maximale Zeitdifferenz25ms geprüft; keine Zeitfusion/HQ-Mittelung.
- Real erfolgreich: setup/oak4/rgbd/20261116-102913-rgbd-fa320e7a/,8Paare,
  maxZeitdifferenz1,727ms/maxSDK-RGB-Alter144,567ms. K beider Ausgaben identisch.
  Gespeicherte PNGs/Masken/Zeiten erneut geprüft, Kamera-Lease danach frei.
- Vorschau geprüft: Roboter/Board sichtbar, Überlagerung grob plausibel,
  Tiefenlücken erhalten; Gesamtbild42,01–42,72% gültig. Keine unabhängige
  Genauigkeitsprüfung oder FoundationPose-Erkennung dieses Roboters behauptet.
-31Offline-Tests/9Subtests PASS. Bedienung/Daten/Quellenbezug OAK4_RGBD.md;
  nächste Prüfung Board/K und Tiefenkanten, spätere Pose mit passendem Mesh/Maske.

## Opt-in-RGB-Stream für CPU-Objekttracking, 2026-11-13

- Nutzer möchte statische und schnelle dynamische6D-Objektpose auf dem Mini-PC.
  Zellpaket uwa_cell_tracking besitzt einen expliziten OAK-Provider auf Domain65;
  kein Kamera-/Roboterstart allein aus Modellerstellung oder normalem Zellstart.
- Bestehender oak4_board_preview.py erhält optionalefps/width/height und
  --tracking-metadata: tatsächlichesOutput-K, Factory-D, manuellerFokus116,
  SDK-synchronesBildalter/Sequenz. Default2000×1500/2fps und bisherige
  GUI-Aufrufe bleiben erhalten; fürTracking explizit unentzerrtes1600×1200/10fps.
  Gemeinsame photos/.capture.lock beibehalten, keine fremdePipeline beendet.
- Begrenzter Livetest:188Frames bei10,012HostFPS; statischePose und116Online-
  Poseupdates bei ruhendemKarton. MaxSDK-Bildalter128ms,24Boardecken/0,256pxRMS
  als separateOptikprüfung. Keine absolutePosengenauigkeit oder echteObjekt-
  Bewegung geprüft. Pipeline geschlossen undLeasefrei bestätigt, keinReset/OTA.
- Anleitung imZellrepo docs/object_tracking.md; Ergebnisse unter
  setup/tracking/carton_cpu_20261113/live/. NurKamera, keineUR-Anbindung.

## Autorisiertes OS1.47-Update und Scanergänzung abgeschlossen, 2026-11-13

- Nutzer bestätigte das angebotene Update ausdrücklich mit „ja bitte“. Offizielles
  Herstellerpaket vor Installation erneut SHA256-geprüft; gleiche OAK4-D R9 mit
  ID1479883285/192.168.8.238. Updater Exit0, danach **OS1.47.0/Agent0.28.0**.
- Frische Werkskalibrierung vor/nach OTA exakt identisch: SHA256
  a07141cce771738c713df4ef62f3719ed2ede411c556bc920089270cc4689eae.
  Produktiver SDK3.12.0 unverändert, keine neuen globalen Kalibrierprofile/TFs.
-15direkt aufeinanderfolgende native8K-Start-/Fotozyklen PASS, Fokus116,
  gleicheIdentität, steigendeGerätezeit, vollständig dekodierte unterschiedliche
  Bilder. Danach vollständiger letzter Fünfkamera-Satz mit unabhängigem
  Stillstandsaudit PASS. Insgesamt16OAK-Aufnahmen seit Update erfolgreich.
- Statisches Board vor/nach Update:24gemeinsameEcken,0,52nativePixelRMS
  Bildverschiebung. Enthält Detektions-/Licht-/Montageeinflüsse, keine neue
  geometrische Genauigkeitsfreigabe. Factory-K/D blieb unverändert.
- Jetzt25/25Scanbilder bestätigt. Index/Übersichten im Zell-Workspace:
  setup/digitization/four_arm_scan_20261113/scan_dataset.json,
  scan_overview.jpg undscan_all_rounds.jpg. Gruppen1–4 OAK-OS1.32.1, Gruppe5
  OS1.47.0 ist ausdrücklich dokumentiert; Fehlversuche/Teilindex bleiben erhalten.
- Während OTA/Nachprüfung keine Arm-, Power-, Brake- oder Programmaktion.
  AlleArmeRUNNING/NORMAL/Stillstand, Fahrcontrollerinaktiv. LinkeProgramme
  STOPPEDbelassen, keine automatische Rückfahrt. Wrist-Konfigurationen restauriert.
- Paket, Updateplan, Rohlogs und Abschlussbericht:
  setup/oak4/stability_20261113/ota/update_validation.json. Wiederholungsprüfung
  ist ein begrenzter Nachweis, keine dauerhafte Stabilitätsgarantie; RGBStandard
  wurde geprüft, HQ-/Tiefenverfahren nach diesem OTA nicht erneut vermessen.
- FolgendeAbschnitte sind historische Zwischenstände vor diesem Abschluss.


## Erneuter OAK-Serienfehler; OS-Update vorbereitet, 2026-11-13

- Nutzer erlaubte Scanfortsetzung nach zunächst neun erfolgreichen nativen Fotos.
  Alle Roboterstellungen erreicht; 20 Wrist-Ansichten und vier OAK-Fotos bestätigt.
  Letzte OAK-Aufnahme wieder Pipeline-Startfehler. Kurze erfolgreiche Testreihe
  deshalb nicht als dauerhafte Behebung ausgeben. Keine weiteren Armziele nötig.
- Die während der Fotos störbare Stillstandsaufzeichnung läuft jetzt separat
  von der Bildarbeit. Echter Audit-PASS für letzte vier Wrist-Fotos; OAK bleibt
  das fehlende25.Bild. Fehlerflags und ursprüngliche Datensätze unverändert.
- SDK3.11 isoliert verglichen, kein Gerätekontakt/kein Bild. Keine Umstellung.
- Offizielles OS1.47-Paket lokal vorbereitet, 2.615.716.662Byte, Hersteller-MD5
  korrekt; SHA256 c0de519ab273a8dac1a327cc639316b5dcf22f4b38972d069bd973b579989639.
  Factorybackup gesichert und unverändert. Kein eigener Reset/OS-Flash.
- Updateplan unter setup/oak4/stability_20261113/ota/update_plan.json. Freigabe
  für dauerhafte Kamera-OS-Änderung1.32.1→1.47.0 mit Neustart noch ausstehend.
- 87 gemeinsame Scan-/Audit-/Kamera-Regressionen bestanden. Voller Datenstand im
  Zell-HANDOVER und scan_dataset_partial.json. Aktuelle Diagnose/Quellen in
  OAK4_STABILITY_2026-11-13.md; frühere Abschnitte sind Zwischenstände.


## OAK wieder funktionsfähig nach Nutzerneustart, 2026-11-13

- Nutzer bestätigt eigenenNeustart/Neuanschluss kurzvorDiagnose; Gerätezeitzu
  Beginnca79s passtdazu. Danach9native8K-FotosPASS:4Baseline,2stationäre
  Fünfkamera-Sätze,3neuerCLI-Prüflauf. KeinSDK-/OS-Wechsel oder eigenerReset.
- BeidevollständigenFünfersets mitStillstandaudit, unabhängigemROS-/GUI-Wächter
  undOriginalsettings-Restaurierung bestanden; maximaleParent-Spinpause17,5ms.
- Neuer CLI: `bash src/oak_camera_calibration/tools/oak4_photo.sh check --count 3 --focus 116`.
  Größen-/Fokus-/ID-/Zeit-/Dekodier-/Payloadprüfung, ersterFehlerbeendetReihe.
 17TestsPASS, echterCheckPASS unter setup/oak4/checks/20261113-124214-72ddab27/.
- FrischeWerkskalibrierung exaktgleichzurSicherungvom12.11. Rohdaten unter
  setup/oak4/stability_20261113/. SDK3.11 lediglichisoliert heruntergeladen,
  nichtverwendet/aktiviert; produktive3.12 unverändert.
- FrühererCrashdump: Discovery-Bindfehler undSensorHw0belegt. Zurückgebliebene
  SDK-Sitzung plausibel, genaueUrsache unbewiesen. Hersteller dokumentiertneuere
  Sensor-/FSYNC-/Sitzungsfixes; keinUpdatefürdieseDiagnoseausgeführt.
- Neuer Nutzerauftrag erlaubtScanfortsetzungnachOAK-PASS; Ausführung liegtim
  Zellrepo work/four-arm-object-scan-run.md. Diagnose selbst bewegtekeinenArm.
- Bedienung/Quellen/Grenzen: OAK4_STABILITY_2026-11-13.md, OAK4_PHOTOS.md.


## OAK im realen Vierarm-Scan, 2026-11-13

- Native Standardfotos mit Fokus116 funktionieren heute intermittierend, Erfolg
  11:12 und11:45. Spätere Pipeline-Starts wiederholt SDK-Pingverlust/FW-crash
  bzw. Device-not-found, auch bei separater Aufnahme nach allen Wristtransaktionen.
  Ursache nicht belegt; kein manueller Reset oder Firmwareflash vorgenommen.
- Vierarm-Scan nach erster erreichter Stellung angehalten, keine vier weiteren
  Runden. Kameraarbeit prozessisoliert: realer stationärer Retest alle4Wrist-HD-
  Fotos und StillstandsauditPASS, ROS-Parent-Spinmax18,2ms; OAK wieder gescheitert.
- Fehlerdaten setup/oak4/photos/20261113-114831-standard-f75b6347/ und
  20261113-115524-standard-6fe31b81/. Erfolgreiche separate Referenz
  20261113-114509-standard-022dd3ee/. SDK-/Kameradienste nicht pauschal beendet.
- Zellstand/Entscheidungsfrage im Zell-Repo docs/parallel_object_scan.md und
  work/four-arm-object-scan-run.md. Vorerst keine automatische neue Armfahrt.


## Neuer Prüfversuch nach Ethernet-Rückkehr, 2026-11-13

- Für den beauftragten Vierarm-Objektscan ein Standard-RGB-Einzelfoto mit
  unverändertem8K/Fokus116 versucht. Gerät1479883285 zunächst erkannt, dann
  missed ping/device gone/MessageQueue closed und FW crash im SDK protokolliert.
  Kein gültiges Foto und keine bestätigte abschließende Rückstellung.
- Fehlerdaten setup/oak4/photos/20261113-110935-standard-2810009d/ erhalten;
  SDK-Crashdump zusätzlich unter ~/.cache/depthai/crashdumps/. Ursache offen,
  nicht als bewiesener Firmwarefehler oder als Nutzereingriff ausgeben.
- Begrenzter zweiter Versuch danach erfolgreich: ein natives8000×6000-PNG,
  tatsächlicher Fokus116,16666µs/ISO255. Sitzung
  setup/oak4/photos/20261113-111253-standard-5b8d982b/. Bild zur Aufbauprüfung
  durchgesehen. Erste Fehleraufnahme unverändert ungültig, Ursache bleibt offen.
- Kein Flash, kein expliziter Geräte-Reset, keine fremden Pipelines/Dienste
  beendet und keine Armkommandos. Ein begrenzter Wiederholungsversuch durchgeführt;
  erste Fehlaufnahme bleibt ungültig. Zell-Arbeitsstand work/four-arm-object-scan-run.md.

Stand: 2026-11-12, Australia/Perth. Status: **Host eingerichtet, LAN-Extremtests
vom 09.11. und spätere Erreichbarkeits-/Bildtests erfolgreich; Roboternetz wieder Ethernet**.

## Gemeinsame mobile Board-Aufnahme,2026-11-12

- Zell-App **UWA Camera Capture** zeigtbeide rechtenWristkameras undOAK4,
  erkenntnur mobilesA4 IDs75–91 undspeichert nativeDreierfotos. KeineArmfahrt.
  Zell-Dokumentation docs/three_camera_capture.md, Skript scripts/camera_capture.sh.
- VorhandenerFotodienst erhielt optional `--focus 0..255` fürRGB; ohneOption
  Verhaltenunverändert. Tatsächlicher8K-Framefokus mussWunschwertentsprechen.
  GUI: standard-Einzelbild mit116manual stattHQ-MittelungdesHandheldBoards.
- Neue tools/oak4_board_preview.py: eigenesSDKKind,voller4:3-8KSensor,
  Ausgabe2000×1500/2fps,NV12→JPEG,AE5sEinlauf,festerFokus116. Teilt
  setup/oak4/photos/.capture.lock mitRGB/Tiefe. VorFotoeigenePipelinebeenden
  UNDfreigegebeneDateisperreabwarten; oakctl-Wrapperendet teilsfrüher.
- EchterGUI-Lauf mitVorschau→nativemDreierfoto→Vorschau→Pause/Sperrfreigabe
  PASS: setup/calibration/three_camera_20261112/gui_check/20261112_154921_20ecc2ad/.
  OAK24/24 mobileEcken inPreviewund8KFoto,RF8/RR24native. KeinGeräteflash,
  Firmware-/Factorykalibrierwechsel oderfremderDienststopp. Pausieren derGUI
  nötig,wennderTiefendienst dieselbephysischeOAK benötigt.

## HQ-Tiefenaufnahme als RViz-Punktwolke,2026-11-12

- Nutzer bittet nach HQ-Tiefenmodus um sichtbare RViz-Anzeige. Vorhandene
  Domain70-Designvorschau erhalten; eigene Domain65-Snapshotansicht geöffnet.
- CLI `bash src/oak_camera_calibration/tools/oak4_photo.sh view-depth`, optional
  --capture DIR. OAK-Tools oak4_depth_rviz.py/geometry.py, keine ROS-Neubaupflicht.
  HQ standardmäßig aktiv, Standardwolke optional, klarer STATIC-/Datumshinweis.
- Frische nativeHQ-Aufnahme: setup/oak4/depth/20261112-145646-depth_hq-437c09ec/.
  Worker speichert jetzt tatsächliche rektifizierte Frame-K/Größe und Referenz-
  extrinsics in Metern. K fx=fy800.60913,cx637.89282,cy398.7670 für1280×800.
  Keine unrektifizierteFactory-K als Ausgabe-K verwendet; alte Aufnahmen ohne
  projection für3D abgewiesen. SDK-Metadatenquelle im JSON protokolliert.
- Kamera-lokale PointCloud2,273323HQ-/429717Standardpunkte, EinheitenMeter;
  TF nur oak4_snapshot_view→oak4_snapshot_rectified_right_optical. Kein world-
  TF/kein global aktiviertes Kalibrierprofil, keine angenommene Weltregistrierung.
- Geöffnet per temporäremBenutzerdienst uwa-oak4-depth-rviz; Config/Quelle/Counts
  unter setup/oak4/rviz/. ROS-Empfang mit endlichen Punkten/korrektemPayload/TF,
  RViz-Abonnent und GUI GlobalStatusOk nachgewiesen.17TestsPASS, neue bekannte
  Pixelprojektion/mm→m/Nullwert-/Kalibrierfehlerprüfungen enthalten.
- Rendererbilder perDesktop-/RViz-Qt-Grab unterWayland nicht zuverlässig prüfbar
  (schwarz); deshalb kein visueller Screenshot-Nachweis behauptet. Punkte-
  empfang/GUIstatus sind unabhängig geprüft. Keine fremdenDienste/Roboter geändert.


## Statischer HQ-Tiefendienst ergänzt,2026-11-12

- Nutzer fragt nach ähnlichem HQ-Verfahren für Tiefe. Bestehenden Fotodienst
  erweitert, keine separate permanente Kamera-Pipeline. Neue Trigger-Services
  `/oak4/depth/capture_{hq,standard,compare}` und `/oak4/depth/status`, Domain65.
  CLI über oak4_photo.sh capture --mode depth_hq (Standard16Frames).
- Native1280×800-Stereo/FAST_ACCURACY/SoftwareLR,10fps; Mono-AE nach Einlauf
  sperren. Keine räumlichen/historischen Softwarefilter, stattdessen zeitlicher
  Median gültiger Werte, mindestens75% Support/Inlier und MAD-Grenze
  max10mm/1%Tiefe. Instabile Werte0, keine Lochfüllung. Keine ISO100-Behauptung.
- Worker/Fusion im OAK-Repo tools/oak4_depth_{capture,fusion}.py, Anleitung
  OAK4_DEPTH.md. Rohframes/Count-/Inlier-/MAD-/Maskenkarten,16bit-mm-PNGs und
  Factorybackup unter setup/oak4/depth/. Gleiche Thread-/Dateisperre wie RGB.
- Installierten Vergleichsservice real PASS geprüft, native1280×800,uint16,
 16Frames57–72/1,500s: setup/oak4/depth/20261112-144815-depth_compare-97e070f4/.
  Standard41,67% gültig, HQ26,87% nach konservativer Aussonderung. Akzeptierter
  medianer zeitlicherMAD3mm; kein absoluterGenauigkeitsnachweis. AndereArm-
  arbeit parallel; kein garantierterStillstand/Kamera-Roboter-Zeitsync.
- Regulärer HQ-Endpunkt ebenfalls real PASS: setup/oak4/depth/20261112-145220-depth_hq-29c6117c/.
  Status CAPTURING währendAufnahme, parallelesRGB abgewiesen,danachREADY.
  14automatisierteTestsPASS; intakte16bit-PNGs/NPZ und Supportmasken geprüft.
- Mono links3000µs/ISO188,rechts3135µs/ISO200 währendBurst konstant. Kein
  Firmware-/Flash-/Kalibrierprofil-/Roboterkommando. Foto-/Tiefenaufträge exklusiv.
  Neue Tests für Fusion/ungültigeDaten/Bewegungskanten; bestehende Foto-Sperr-
  Fehler-/Timeouttests erhalten. Agentenhinweise/README in beiden Repos ergänzt.


## Wiederverwendbarer OAK4-Fotodienst,2026-11-12

- Nutzer beauftragt nach erfolgreichem Standard/HQ-Vergleich dauerhafte Ablage
  als Service und sichtbare Dokumentation für spätere Agenten.
- Implementierung im OAK-Repo `tools/oak4_photo{.sh,_service.py,_capture.py}`,
  Anleitung `OAK4_PHOTOS.md`. CLI ohne ROS, Trigger-Services unter `/oak4/photo/`
  (capture_hq/capture_standard/capture_compare/status), Domain65/LOCALHOST.
- Installiert/aktiviert: systemd-user `uwa-oak4-photo.service`; idle ohne Kamera.
  Bestehende isolierte Laufzeit `.venvs/oak4` (DepthAI3.12) und oakctl verwendet;
  Inventar-IP/Geräte-ID zentral aus Zellrepo, keine temporären Chatabhängigkeiten.
- HQ ISO100, max90ms, acht echte48MP-Frames mit konstantemFokus/WB, nativePNG.
  Sensor10fps, nur angeforderte Vollbilder übertragen. Keine Rohsensor-/HDR-
  Aufnahme, keine Bewegungskompensation oder automatische Roboterfahrt.
  Exklusiver SDK-Zugriff, kein automatisches Stoppen fremder Kameradienste.
- Reale Serviceprobe PASS: setup/oak4/photos/20261112-135950-compare-cf3a4ee9/,
  drei intakte8000×6000-PNGs, StandardISO309/16,666ms, HQISO100/51,498ms,
  Fokus107/WB4138K, achtverschiedeneFrames. Status währenddessen erreichbar,
  zweiteAufnahme abgewiesen, danachREADY. Sechs Fehler-/Sperr-/TimeouttestsPASS.
- Finale reguläre HQ-Serviceprobe nach dem letzten Dienstupdate ebenfalls PASS:
  setup/oak4/photos/20261112-140403-hq-f3cec77a/, ISO100, acht unterschiedliche
  native48MP-Frames, exposure_limited=false. Benutzerdienst aktiv und enabled.
- Agentenhinweise/README in beiden Repos und Workspace-Einstieg ergänzt.
  Ergebnisse dauerhaft in setup/oak4/photos/; keine Bilddateien im Git.


## Grobe OAK-Extrinsics aus vorhandenemFoto,2026-11-12

- Folgeauftrag: Pose zunächst relativ rechtemTisch schätzen und passendeUR-
  Sichtstellungenentwerfen. Nur EEPROM-K/D gelesen, keineKalibrierunggeschrieben,
  keine Kameraparameter-/UR-Befehle. Gerät wieder geschlossen.
- Standard4000×3000-K auf8000×6000 skaliert,alle14Distortionwerte; Factory-
  Linsenstellung116,Foto-AF unbekannt. Tischboard-PnP getrennt: rechts1,708px,
  links0,460px. RechteTischmitte→Optik grob[.806,.025,.958]m/33,54°nachunten,
  Boardposition/-yaw alsModellannahme. Kein finalesOAK-Extrinsicsprofil.
- Rohbackup/Schätzmatrizen/Sensitivität lokal setup/calibration/oak_pose_20261112/.
  UmfangreicherArm-/SichtentwurfimZellrepo docs/oak_pose_and_shared_views_2026-11-12.md;
  nurDesign/RViz-Domain70, keineechtenArmebewegt.

## Drei UWA-ChArUco-Boards im nativen8K-Foto,2026-11-12

- Nutzerauftrag: Vorbereitung externerOAK-Kalibrierung, dreiBoards gleichzeitig
  im echtenFoto prüfen. OAK238 überDepthAI3.12 exklusiv geöffnet, Live-Dienst
  war inaktiv; keine anderen Dienste/Roboter gesteuert. Danach Gerät geschlossen.
- Vorhandenes rgb_full-Profil/IMX5868000×6000,NV12,Ausgabe1fps und5sWarmup.
  OriginalPNG tatsächlich8000×6000; kein Hochskalieren. Schnappschuss und JSON
  unter `$UWA_WS/setup/oak4/captures/boards_20261112/`, keine Fotos insGit.
- OpenCV5-ID-getrennteChArUco-Detektion aufOriginalauflösung: linkesTischboard
 0–16,rechtes50–66,mobilesA4 75–91; **je17Marker und24Ecken** erkannt.
  `detection.json` enthält Ecken/IDs/Pixelkoordinaten undOriginalSHA256;
  `boards-annotated-8k.jpg`/`boards-overview.jpg` zeigen getrennterBoard-Beschriftung.
- Keine Pose geschätzt/keine OAK-Extrinsics aktiviert. Board-Sichtbarkeit ist
  Voraussetzung, keine fertige metrische Kalibrierung. Globale gültigeWrist-
  Kalibrierung imZellrepo separat als hardware_20261112_v1 aktiviert.

## Aktueller Netzwerkstand nach Kabeltausch, 2026-11-10

Nutzer meldet Kabel ersetzt. Roboter-/Kameranetz wieder über Ethernet;
PC192.168.8.209 auf enp87s0, keine temporären Funk-Annahmen weiter anwenden.
Keine Kameraprofile oder Internetverbindungen durch diese Dokumentationspflege
geändert. Die nachfolgenden Erreichbarkeits-/5-fps-Werte sind frühere Messdaten.

## Historisch: Erreichbarkeit vor Kabeltausch, 2026-11-10

- PC laut Nutzer vorübergehend per WLAN wegen defektem PC-Router-LAN-Kabel;
  OAK und URs bleiben kabelgebunden am Router. Bestätigt PC192.168.8.209/24
  aufwlp88s0f0, Route zur OAK192.168.8.238 über WLAN; enp87s0 DOWN.
- OAK viaoakctl alsOAK4-D R9, ID1479883285, OS1.32.1/Agent0.20.0 erreicht.
  Je40 Pings ohne Verlust, OAK-RTT Mittel6,52ms, Maximum14,52ms.
- Kurzer SDK-Test640×480,NV12,5fps nach3s Einlauf:52 Frames über10,21s,
  **4,997fps**, ca18,9Mbit/s Bildnutzdaten. Danach geschlossen. Der alte
  Livedienst war vorher inaktiv und wurde nicht dauerhaft gestartet.
- UR-Zuordnung: `right_rear`=192.168.8.170, `right_front`=192.168.8.103;
  beide Dashboard-Server lesend erreicht, keine Bewegungs-/Zustandsbefehle.
- WLAN-Linkraten sind kein Nutzdatendurchsatz. Die folgenden48MP/HFR-/Tiefen-
  Messungen wurden am09.11. über2,5-Gbit-Ethernet gemacht und gelten dafür
  unverändert als historische LAN-Ergebnisse, nicht als WLAN-Nachweis.
- Bericht im Zellrepo `docs/hardware_network_2026-11-10.md`, Inventar dort
  `config/hardware_inventory.yaml`; lokale Artefakte unter
  `~/UWA_ws/setup/logs/hardware-wifi-2026-11-10/`.

## Nutzerauftrag

Eine per Ethernet angeschlossene Luxonis OAK4-D auf dem Ubuntu-26.04-Rechner
einrichten; vorhandenen Code in diesem Repository berücksichtigen. Ein Livebild
öffnen und getrennt maximale Auflösung, maximale Bildfrequenz, Tiefendaten mit
höchster Qualität sowie mit höchster Geschwindigkeit untersuchen. Gewünschte
Extrema sind Prüfaufträge, noch keine bestätigten Leistungswerte.

## Ausgangslage

- ROS 2 Lyrical vorhanden; DepthAI-ROS-Pakete Version 3.4.0 installiert.
- Alter Repository-Code erwartet teils `depthai_ros_driver_v3`, Jazzy und
  `~/colcon_ws`; lokal heißt das installierte Treiberpaket `depthai_ros_driver`.
- Alte GUI begrenzt RGBD auf 1920×1080 / 15 Hz. Das ist eine damalige
  Stabilitätsentscheidung dieser GUI und kein ermitteltes OAK4-Hardwarelimit.
- Ethernet-Hostadresse zu Beginn 192.168.8.243/24 auf `enp87s0`, Internetroute
  über 192.168.8.1. Bestehende Verbindung nicht für die Kamera ersetzen.
- Der Auftrag betrifft nur Kamera und Hostsoftware; keine Roboterbewegungen.

## Einrichtung und Ergebnis

- OAK-Agent: OAK4-D R9, IP **192.168.8.238**, Luxonis OS **1.32.1**, Agent0.20.0.
  DepthAI identifiziert dasselbe Gerät als OAK-4-PRO / RVC4. RGB IMX586,
  Stereo OV9282. Link auf `enp87s0` **2500 Mbit/s**; Netzwerkroute erhalten.
- `setup/oak4/bin/oakctl` **0.31.1** aus offizieller Luxonis-Quelle installiert.
  Discovery und Geräteinfos erfolgreich. Kein Geräte-Reset/Firmware-Update.
- `.venvs/oak4`: Python3.14.4, DepthAI3.12.0, opencv-python5.0.0.93,
  numpy2.5.4. Venv mit `--without-pip` und offiziellem get-pip aufgebaut,
  weil systemweites ensurepip fehlt. ROS-/System-Python unverändert.
- Livefenster über OpenCV / eigenen Benutzerdienst **uwa-oak4-live** erfolgreich;
  RGB-Vorschau ungefähr30fps. Nur dieser Dienst wird vom Helfer ersetzt/gestoppt.
  Sauberer SIGINT-Stopp mit erfolgreicher Messdatei und anschließender Neustart
  geprüft. Fehlenden gebündelten Qt-Schriftpfad nach cv2-Import auf Systemfonts
  korrigiert. Damals blieb die RGB-Vorschau geöffnet; beim Netzwerkcheck
  am10.11. war der Dienst bereits inaktiv. ROS-Testprozesse damals beendet.
- Wiederholbares Setup: `tools/setup_oak4.sh`, gepinnte SDK-Abhängigkeiten,
  `tools/oak4.sh` für Live/Test/Stop/Status. Kein globaler pip-Eingriff.
- DepthAI-WHEEL hat Leerzeile vor unterstützten Plattform-Tags; `pip check`
  meldet deshalb irreführend unsupported platform. Native Imports und alle
  Hardwaretests funktionieren; keine installierte Metadatei verändert.
- Alte Launch-Dateien und Paketmanifest verwenden jetzt `depthai_ros_driver`.
  Historische Hand-Eye-TFs erhalten; neuer neutraler Standalone-Start
  `oak4_ethernet.launch.py` mit `config/oak4_ethernet.yaml`.
- Paket mit Lyrical erfolgreich gebaut. ROS-RGB und Tiefe plus je CameraInfo
  tatsächlich empfangen. Nicht ausgerichtete Stereo-Tiefe benötigt ausdrücklich
  `stereo.i_board_socket_id: 2`, sonst benennt Treiber3.4.0 sie fälschlich RGB.
  `i_aligned: false` ist der gültige Parameter, nicht `i_align_depth`.
  Testdomain65 und lokale Discovery; keine Roboter-Hardware gestartet.

## Echte Leistungsmessungen vom 2026-11-09 über LAN

15s nach4s Warmup, ohne GUI, IR aus, Kamera sehr nah am Tisch / vor heller Wand.
Lokale vollständige JSONs/Logs/PNG/JPEG unter `~/UWA_ws/setup/oak4/measurements/`;
keine privaten Bilder ins Git übernehmen. Profile und Interpretation siehe
[OAK4_ETHERNET.md](OAK4_ETHERNET.md).

| Profil | Am Host | Empfang |
|---|---|---:|
| RGB volle Auflösung, 4fps angefordert | 8000×6000 NV12 | 3,99fps |
| RGB schnell, Sensor720p@480 | 320×180 NV12 | 476,10fps |
| RGB Sensor1080p@240 | 640×360 NV12 | 239,56fps |
| Stereo ACCURACY + Softwarefilter | 1280×800 mm | 25,48fps |
| Stereo HIGH_DETAIL + extended + Filter | 1280×800 mm | 25,34fps |
| NeuralDepth EXTRA_LARGE | 1248×780 mm | 10,15fps |
| Stereo FAST_DENSITY | 640×400 mm | 59,98fps |
| Stereo FAST_DENSITY volle Größe | 1280×800 mm | 44,88fps |

- Keine Behauptung, dass480 vollständige720p-Bilder/s am PC ankommen: hohe
  FPS-Tests verkleinern die Ausgaben und nutzen beschnittene HFR-Sensormodi.
- Sensor meldet48MP bis18,9fps,720p bis480,42fps,1080p bis240,18fps;
  Stereo-Sensoren maximal60fps. Sensor- und Übertragungsgrenzen trennen.
- 48MP@4fps erreicht knapp295MB/s Nutzdaten. Erfolgreicher Betriebspunkt,
  keine abschließend bewiesene Transportobergrenze. Standardprofil jetzt4fps.
- Nur etwa11% gültige Pixel im strengen klassischen Tiefenprofil,35% beiNeural,
  99% im schnellen Profil. Szene teils unterhalb Nahgrenze/strukturarm.
  Punktdichte ist kein Genauigkeitsnachweis; keine vermessene Referenz vorhanden.
- Im letzten ROS-Test ohne RGB-Ausrichtung RGB ca19,6fps und Stereo ca29,5fps
  gemessen; ROS-Treiber3.4.0 nutzt nicht denselben expliziten HFR-Sensormodus
  wie die SDK-Tests. Keine ROS-Maximalleistungsbehauptung daraus ableiten.
  RGB- und Stereo-CameraInfo stimmen jeweils in Dimensionen und optischen Frames
  mit ihren Bildern überein. `measurements/ros-preview.json` enthält Endstand.

## Bedienung und spätere Arbeit

### Identifikation der unbeschrifteten USB-Zusatzkamera, 2026-11-09

- Nutzer korrigiert die bisherige Vermutung OAK-D-S2-FF und schließt ein
  unbeschriftetes Gerät per USB-C an. Genau dieses USB-Gerät geöffnet;
  Ethernet-OAK4 und Simulation nicht gestoppt/geändert.
- Ausgelesen: EEPROM-Produktname **OAK-D Pro AF**, SDK **OAK-D-PRO-AF**,
  Plattform **RVC2**, Board **DM9098**, Revision **R6M2E6**,
  Geräte-ID **18443010314F3B1300**. Damit ist diese Kamera als Pro-Autofokus-
  Variante identifiziert; die zweite Zusatzkamera ist noch nicht geprüft.
- Sensoren: CAM_A **IMX378**,4056×3040, Autofokus=true; CAM_B/C je **OV9282**,
  1280×800, Autofokus=false. Sensor-Shutter laut Luxonis: IMX378 Rolling,
  OV9282 Global. USB bei geöffnetem Gerät **SUPER** (USB3).
  Reine Sensor-Modustabellen ausgelesen, keine FPS-/Bildqualitätsmessung.
- Fehlende USB-Zugriffsrechte behoben: `/etc/udev/rules.d/60-luxonis-oak.rules`,
  beschränkt auf Vendor03e7, MODE0660, Gruppeplugdev, TAGuaccess. Benutzer ist
  Mitglied inplugdev. Quelle im Repo `tools/60-luxonis-oak.rules`; Regeln geladen
  und nur passende USB-Geräte getriggert. SDK-Zugriff danach ohne sudo erfolgreich.
- Nur normale flüchtige SDK-Verbindung/RAM-Start und Lesezugriff auf Kalibrierung;
  keine Flash-/Factory-Reset-/Kalibrierschreiboperationen, keine IR-Aktivierung.
  Gerät nach Auslesen wieder geschlossen.
- Diagnose und Factory-Kalibrierungsbackup lokal unter
  `~/UWA_ws/setup/oak4/usb-identification/{device,factory-calibration}.json`.
  Inventar im Zellrepo entsprechend korrigieren; historischen S2-FF-Vermutungen
  nicht als bestätigte Geräteidentität folgen.

### Weitere Bedienung

- Folgeauftrag: OAK4-D als statische Übersichtskamera auf Stativ rechts in die
  Gazebo-Zelle aufgenommen. Umsetzung/Designparameter im Schwesterrepo
  `multi_arm_manipulation_UWA`, siehe dessen `docs/oak_overview.md` und
  `HANDOVER.md`. Die echte Kamera steht laut Nutzer rechts und schaut auf die
  Tischplatten; genaue Montage ist offen. Stativ laut Nutzer höchstens2m;
  jetzt virtuelle Pose[1.8,-0.8,2]m, Ziel[0,-0.1,.95]m. Frühere3m-/2,6m-Posen
  sind historisch, keine gemessenen Hardware-Extrinsics. Zwei zusätzliche OAKs
  sind für mögliche tote Winkel verfügbar; erste als OAK-D Pro AF identifiziert,
  zweite noch ungeprüft. Keine Anbindung als Zell-Zusatzkameras erfolgt.
  Echte OAK-/SDK-Einstellungen dabei nicht geändert.

- Nutzerfrage vom2026-11-09: Graustufen für höhere Kombination aus Auflösung/FPS
  und Global-Shutter-Verfügbarkeit. Herstellerabgleich: IMX586 ist Rolling
  Shutter; beide OV9282 sind echte Mono-/Global-Shutter-Sensoren, auf RVC4
  derzeit1280×800@60fps (bestätigt auch durch lokale Sensorabfrage). Der
  Farbsensor lässt sich durch Graustufenkonvertierung nicht auf Global umstellen.
- Geräteinterne GRAY8-Ausgabe/Konvertierung spart Übertragungsdaten, erhöht
  aber nicht die Sensor-Auslesegrenzen. GRAY8 hat1Byte/Pixel gegenüber1,5 bei
  dem bisher getesteten NV12, also theoretisch bis1,5-fache Transportkapazität,
  nicht3-fach. Erst am Host konvertieren spart keine Ethernet-Bandbreite.
  48MP@etwa6fps statt4fps ist nur eine Bandbreitenabschätzung; kein gemessener
  GRAY8-Betriebspunkt. Für diese Rückfrage keine Kamera-/Livestream-Unterbrechung
  und kein zusätzlicher Leistungsnachweis durchgeführt.
- Quellen: https://docs.luxonis.com/hardware/products/OAK%204%20D ,
  https://docs.luxonis.com/hardware/sensors/IMX586 ,
  https://docs.luxonis.com/hardware/sensors/OV9282 ; GRAY8-Konvertierung im
  offiziellen DepthAI-v3-FeatureTracker-Beispiel über ImageManip dokumentiert.

- Einstieg/Bedienung: [README.md](README.md), Details [OAK4_ETHERNET.md](OAK4_ETHERNET.md).
- Nach Tests RGB-Livebild wieder geöffnet. SDK und ROS können dasselbe Gerät
  nicht gleichzeitig exklusiv verwenden. `oak4.sh live` ersetzt nur eigenes SDK-
  Fenster; fremden ROS-Treiber vorab gezielt beenden.
- Für belastbare Tiefengenauigkeit später ebenes vermessenes Ziel, definierte
  Distanzen, Bewegung/Beleuchtung und optional IR-Projektion vergleichen.
  Aktuelle Tests verwenden IR aus; keine IR-Optimierung oder Langzeitlastprüfung.
- Bestehende MuR-GUI und Hand-Eye-/Roboterfunktionen sind damit nicht vollständig
  auf Lyrical portiert/geprüft. Diese Aufgabe testete ausschließlich Kamera.
