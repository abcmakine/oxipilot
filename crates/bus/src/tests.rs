// SPDX-License-Identifier: GPL-3.0-or-later
//! Bus sözleşme testleri.

extern crate std;

use super::*;

#[test]
fn yeni_abone_yalnizca_sonraki_mesajlari_gorur() {
    let t: Topic<u32, 4> = Topic::new();
    t.publish(1);
    let mut s = t.subscribe();
    assert_eq!(s.try_recv(), None);
    t.publish(2);
    assert_eq!(s.try_recv(), Some(2));
    assert_eq!(s.try_recv(), None);
}

#[test]
fn en_eskiden_abone_arabellekteki_gecmisi_gorur() {
    let t: Topic<u32, 4> = Topic::new();
    for i in 0..6 {
        t.publish(i);
    }
    let mut s = t.subscribe_from_oldest();
    let mut buf = [0; 8];
    assert_eq!(s.drain_into(&mut buf), 4);
    assert_eq!(&buf[..4], &[2, 3, 4, 5]);
    assert_eq!(
        s.lost(),
        0,
        "abone başladığında zaten silinmiş olanlar kayıp sayılmaz"
    );
}

#[test]
fn geride_kalan_abone_kaybini_sayar_ve_en_eskiden_surer() {
    let t: Topic<u32, 4> = Topic::new();
    let mut s = t.subscribe();
    for i in 0..10 {
        t.publish(i);
    }
    assert_eq!(s.pending(), 4);
    assert_eq!(s.try_recv(), Some(6));
    assert_eq!(s.lost(), 6);
    assert_eq!(s.try_recv(), Some(7));
    assert_eq!(s.lost(), 6);
}

#[test]
fn aboneler_birbirinden_bagimsizdir() {
    let t: Topic<u32, 8> = Topic::new();
    let mut hizli = t.subscribe();
    let mut yavas = t.subscribe();
    t.publish(10);
    t.publish(20);
    assert_eq!(hizli.try_recv(), Some(10));
    assert_eq!(hizli.try_recv(), Some(20));
    // Hızlı abonenin okuması yavaşın imlecini etkilemez.
    assert_eq!(yavas.try_recv(), Some(10));
    assert_eq!(yavas.pending(), 1);
}

#[test]
fn son_deger_imlecsiz_okunur() {
    let t: Topic<u32, 2> = Topic::new();
    assert_eq!(t.latest(), None);
    t.publish(5);
    t.publish(6);
    t.publish(7);
    assert_eq!(t.latest(), Some(7));
    assert_eq!(t.published(), 3);
}

#[test]
fn bosaltma_arabellek_dolunca_kalanlari_korur() {
    let t: Topic<u32, 8> = Topic::new();
    let mut s = t.subscribe();
    for i in 0..5 {
        t.publish(i);
    }
    let mut buf = [0; 3];
    assert_eq!(s.drain_into(&mut buf), 3);
    assert_eq!(buf, [0, 1, 2]);
    assert_eq!(s.pending(), 2, "sığmayan mesajlar kaybolmamalı");
    assert_eq!(s.drain_into(&mut buf), 2);
    assert_eq!(&buf[..2], &[3, 4]);
    assert_eq!(s.lost(), 0);
}

#[test]
fn kapasite_bir_iken_calisir() {
    let t: Topic<u8, 1> = Topic::new();
    let mut s = t.subscribe();
    t.publish(1);
    t.publish(2);
    assert_eq!(s.try_recv(), Some(2));
    assert_eq!(s.lost(), 1);
}

#[test]
fn konu_static_olarak_tutulabilir() {
    // Platform katmanı bus'ı `static` tutabilmeli; `static mut` gerekmemeli.
    static T: Topic<u16, 4> = Topic::new();
    let mut s = T.subscribe();
    T.publish(42);
    assert_eq!(s.try_recv(), Some(42));
}

#[test]
fn eszamanli_yayim_ve_okuma_sirayi_ve_hesabi_korur() {
    // Kesme içinde yayımlayan sürücü + görevde okuyan abone senaryosunun host
    // karşılığı: her mesaj ya alınır ya kayıp sayılır, sıra asla bozulmaz.
    const ADET: u64 = 50_000;
    let t: Topic<u64, 16> = Topic::new();
    let mut s = t.subscribe();
    std::thread::scope(|sc| {
        sc.spawn(|| {
            for i in 0..ADET {
                t.publish(i);
            }
        });
        let mut alinan = 0u64;
        let mut son: Option<u64> = None;
        while son != Some(ADET - 1) {
            if let Some(m) = s.try_recv() {
                if let Some(p) = son {
                    assert!(m > p, "sıra bozuldu: {p} sonrası {m}");
                }
                son = Some(m);
                alinan += 1;
            }
        }
        assert_eq!(
            alinan + s.lost(),
            ADET,
            "alınan + kayıp = yayımlanan olmalı"
        );
    });
}
