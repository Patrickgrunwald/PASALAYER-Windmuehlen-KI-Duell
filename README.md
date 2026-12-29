# PASALAYER · Windmühlen-KI-Duell

**ChatGPT 6.3 Astra gegen Claude Opus 5.6** – gleicher Konstruktionsauftrag, zwei konkrete Lösungen, ein praktischer 3D-Drucktest auf dem Bambu Lab P2S. Ziel: Eine Windmühle mit Kurbel, Zahnradgetriebe und vier Flügeln als Print-in-Place-Modell – ohne Montage und ohne Stützmaterial. Zehn Kurbelumdrehungen sollen 15 Rotorumdrehungen ergeben.

## Dateien zum Ausprobieren

| Modell | STL (Original) | Python-Quellcode (Original) |
| --- | --- | --- |
| ChatGPT (türkis) | [STL herunterladen](ChatGPT/gpt_Windmuehle.stl) | [Python](ChatGPT/gpt_Windmuehle.py) |
| Claude (pink) | [STL herunterladen](Claude/claud_Windmuehle.stl) | [Python](Claude/claude_windmuehle.py) |

**[Vollständiger Prüfbericht als PDF](Pruefbogen/PASALAYER_Windmuehlen_Pruefbogen_FINAL_V4.pdf)** · [Alle Fotos](Bilder/) · [Vollständiger Original-Prompt (TXT)](Windmuehle_Prompt.txt)

| ChatGPT – türkis | Claude – pink |
| --- | --- |
| <img src="Bilder/gpt-vorne.jpeg" alt="ChatGPT Windmühle, Vorderseite" width="300"> | <img src="Bilder/claude-vorne.jpeg" alt="Claude Windmühle, Vorderseite" width="300"> |

## Testergebnis vom 29.12.2026

| Kriterium | ChatGPT 6.3 Astra | Claude Opus 5.6 |
| --- | ---: | ---: |
| Bearbeitungszeit der KI | 47 min 22 s | ca. 23 min |
| Filament laut Slicer | 312,04 g | 206,44 g |
| Druckzeit laut Slicer | 20 h 09 min | 12 h 35 min |
| Zahnräder (Kurbel / Rotor) | 30 / 20 | 42 / 28 |
| Übersetzung | 1,5 : 1 | 1,5 : 1 |
| Mit Stützmaterial | nein | nein |
| Funktion direkt nach dem Druck | ja | ja |
| Sichtbarer Druckfehler | Filamentknäuel unter der Dachhaube | keiner auf den Fotos erkennbar |
| Endwertung (22 gleich gewichtete Kriterien) | **95,5 / 100** | **100 / 100** |

Claude gewann diesen Test: 105,60 g weniger Filament (33,8 %) und 7 h 34 min weniger Druckzeit (37,6 %), jeweils nach Slicer-Angaben. ChatGPT hat die detailreichere Fassade; beide Modelle haben eine funktionierende Mechanik. Die Bewertung gilt für diese **zwei konkreten Entwürfe und diesen einen Versuch**, nicht allgemein für die KI-Modelle.

Im Prüfbericht sind die Videoanalyse rechts, die praktische Testerbestätigung links und rechnerisch abgeleitete Werte ausdrücklich getrennt dokumentiert. Die Kurbelspielergebnisse sind indirekte Videoabschätzungen, keine kalibrierten Messungen. Die Kriterien für Druckqualität und Design wurden nach dem Test ergänzt und die 22 Kriterien auf 100 Punkte normiert.

## Nachbauen

1. Die gewünschte STL unverändert in den Slicer importieren. Die drei verbundenen Körper (Gehäuse, Kurbel, Rotor) bilden eine zusammenhängende Druckaufgabe; die Orientierung der STL beibehalten.
2. Druckbettgröße, Material, erste Schicht, Freigänge und Druckvorschau prüfen. Druck- und Materialangaben oben sind Schätzungen des verwendeten Slicers und können mit anderen Einstellungen abweichen. Beide Testdrucke wurden mit PLA auf einem Bambu Lab P2S ohne Stützen gefertigt.
3. Modell erst nach Abkühlung vorsichtig von der Druckplatte lösen, aufstellen und die Kurbel mit leichter Fingerkraft drehen. Bei Blockade stoppen, nicht gewaltsam freibrechen. Bewegliche Teile und mögliche scharfe Stellen beachten; das Modell wurde **nicht als Kinderspielzeug geprüft**.

### STL aus dem Python-Quellcode erneut exportieren

Originaldateien und ihre Namen sind in den beiden Unterordnern enthalten. Beide Programme erzeugen eine neue Datei `Windmuehle.stl` (nicht die mitgelieferte STL). Python 3.12, numpy und manifold3d werden benötigt; für ChatGPT stehen die genauen Paketversionen im Skript. In einem passenden virtuellen Python-Environment kann die Datei jeweils ausgeführt werden:

```sh
python -m pip install manifold3d==4.0.0 numpy==2.5.5
cd ChatGPT
python gpt_Windmuehle.py
```

Für Claude (vom Repository-Hauptverzeichnis aus):

```sh
cd Claude
python claude_windmuehle.py
```

Im Test wurde die ChatGPT-STL bytegenau reproduziert; bei Claude stimmte die Geometrie überein, nicht die Byte-Reihenfolge. Weitere Einzelheiten im Prüfbericht. Änderungen an Maßen und Spiel benötigen eine erneute Geometrie- und Druckprüfung.

## Über PASALAYER

- [YouTube-Kanal @PASALAYER](https://www.youtube.com/@PASALAYER)
- [pasalayer.com](https://pasalayer.com)

Die Unterlagen dienen zur nachvollziehbaren Dokumentation und zum Nachvollziehen des Tests. Es wird keine über die geltenden Rechte hinausgehende Lizenz erklärt.
