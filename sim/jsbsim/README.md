# JSBSim köprüsü

Oxipilot'u [JSBSim](https://github.com/JSBSim-Team/jsbsim) ile uçurur. JSBSim
bağımsız bir uçuş dinamiği motorudur: rijit cisim entegrasyonu, WGS84 yer
çekimi ve geodezi, standart atmosfer ve yay-sönümleyici yer teması. Rotor ve
motor modeli bu adaptördedir (`oxi_jsbsim.py`), uçak tanımı
`aircraft/oxiquad/oxiquad.xml`.

Protokol: `sim/simlink` (`oxi-simlink`). Otopilot tarafı her simülatör için
aynıdır: `sim-runner --external`.

## Çalıştırma

    python -m venv target/simvenv
    target/simvenv/Scripts/python -m pip install jsbsim==1.3.3   # Linux: bin/python

    cargo build --release -p sim-runner
    target/release/sim-runner --external 127.0.0.1:9002 --expect-hover --log target/jsbsim.oxl
    target/simvenv/Scripts/python sim/jsbsim/oxi_jsbsim.py --duration 40   # ikinci terminal

    cargo run --release -p replay -- target/jsbsim.oxl --tol 0

Ya da tek komutla, CI'daki gibi: `bash tools/ci/kapilar.sh jsbsim`.

Profil: yerde 5 s → arm → PositionHold'da 5 m'ye tırman → 15 s tut → in → disarm.
`--expect-hover` ölçütleri: hedef irtifanın %80'i, tutma sapması < 0.5 m, yatay < 1 m,
eğim < 5°, yere değiş < 2 m/s, sonunda disarm.

## Lisans

Bu dizindeki dosyalar Apache-2.0'dır. JSBSim LGPL-2.1'dir ve **ayrı bir süreç**
olarak çalışır, UDP üzerinden konuşur; Oxipilot'un hiçbir crate'ine bağımlılık
olarak girmez (docs/lisanslama.md §3 etkilenmez).

## Sınırlar

- Rotor modeli (itki ∝ komut², birinci derece gecikme, yaw momenti) ve araç
  parametreleri çekirdeğinkiyle aynıdır; model hatasına dayanıklılık henüz
  denenmedi.
- Esinti, titreşim ve pervane aerodinamiği yok; sensör gürültüsü basit
  Gauss'tur.
