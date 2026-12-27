# LiDAR Destekli RRT* Mobil Robot Yol Planlama ve Engel Kaçınma

## 1. Proje Hakkında

Bu proje, iki tekerlekli diferansiyel sürüşlü bir mobil robotun statik ve dinamik engeller içeren bilinmeyen bir ortamda güvenli şekilde hedefe ulaşmasını amaçlamaktadır.

Çalışma kapsamında MATLAB ortamında sanal bir mobil robot simülasyonu geliştirilmiştir. Robot, başlangıçta ortamın tamamına ait harita bilgisine sahip değildir. Çevresini 360° sanal LiDAR sensörüyle algılamakta, elde edilen ölçümlerle haritasını güncellemekte ve RRT* algoritmasıyla yol planlaması gerçekleştirmektedir.

## 2. Kullanılan Yöntemler

- 360° Sanal LiDAR ile çevre algılama
- Bilinmeyen, boş ve dolu hücrelerden oluşan harita yapısı
- RRT* tabanlı yol planlama
- Statik ve dinamik engel modelleme
- Engel şişirme ve güvenlik payı uygulaması
- Yol kısaltma ve yumuşatma
- Pure Pursuit yol takip kontrolü
- Dinamik engel algılama ve yeniden planlama
- Robot gövdesi için çarpışma kontrolü

## 3. Simülasyon Parametreleri

| Parametre | Değer |
|---|---|
| Çalışma alanı | 20 × 20 m |
| Robot tipi | Diferansiyel sürüşlü |
| Robot yarıçapı | 0,30 m |
| LiDAR tarama açısı | 360° |
| LiDAR ışın sayısı | 360 |
| Maksimum LiDAR mesafesi | 5 m |
| Statik engeller | 9 adet |
| Dinamik engeller | 3 adet |
| Kontrol zaman adımı | 0,1 s |

## 4. Simülasyon Sonuçları

MATLAB simülasyonunda elde edilen sonuçlar:

- Hedefe ulaşma durumu: Başarılı
- Simülasyon süresi: 83,3 saniye
- Toplam kat edilen yol: 32,9 m
- Yeniden planlama sayısı: 9
- Çarpışma adımı: 0

Bu sonuçlar tanımlanan simülasyon senaryosuna aittir.

## 5. Proje Dosyaları

| Dosya | Açıklama |
|---|---|
| `main.tex` | LaTeX rapor kaynak kodu |
| `Mobil Robotlar Final Ödevi.pdf` | Final proje raporu |
| `robot_rrt_lidar_onur_.m` | MATLAB simülasyon kaynak kodu |
| `matlab_sonuc.png` | Simülasyon sonuç görüntüsü |
| `robot_rrt_lidar.mp4` | Hareketli simülasyon videosu |

## 6. Çalıştırma

1. MATLAB kaynak kodunu bilgisayarınıza indirin.
2. MATLAB ortamında dosyanın bulunduğu klasöre gidin.
3. `robot_rrt_lidar_onur_.m` dosyasını açın.
4. Run komutuyla simülasyonu başlatın.
5. Simülasyon tamamlandığında sonuçları ve oluşturulan video dosyasını inceleyin.

## 7. Kullanılan Yazılımlar

- MATLAB
- LaTeX / Overleaf
- GitHub

## 8. Çalışmanın Sınırlılıkları

Bu çalışma yazılım tabanlı bir simülasyondur. Fiziksel robot veya gerçek LiDAR donanımı kullanılmamıştır. Dinamik engellerin gelecekteki konumlarını tahmin eden bir algoritma bulunmamaktadır. Sonuçlar tanımlanan simülasyon senaryosu için değerlendirilmiştir.

## 9. Proje Bilgileri

**Hazırlayan:** Onur Karataş

**Üniversite:** Bursa Teknik Üniversitesi

**Ders:** Mobil Robotlar

**Proje:** Final Projesi
