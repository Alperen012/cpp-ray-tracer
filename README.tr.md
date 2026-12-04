# Özyinelemeli Işın İzleyici (C++17)

[English](README.md) | **Türkçe**

[![build](https://github.com/Alperen012/cpp-ray-tracer/actions/workflows/build.yml/badge.svg)](https://github.com/Alperen012/cpp-ray-tracer/actions/workflows/build.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

Verimli, çok iş parçacıklı, özyinelemeli bir C++17 ışın izleyici (ray tracer). Saf üçgen ağları (mesh), keyfi dönüşümlerle ağ örnekleme (instancing), düzleştirilmiş Sınırlayıcı Hacim Hiyerarşisi (BVH), nokta ışıklar ve üçgen yönlü ışıklarla Blinn-Phong gölgelendirme, özyinelemeli ayna yansımaları ve bilineer UV doku eşleme desteklenir.

![Satranç oyun sonu, 214 bin üçgen](scenes/chess.png)

---

## 1. Derleme ve Çalıştırma

### Seçenek A: `Makefile` / `g++` (Linux, macOS, MSYS2/MinGW)
```bash
make 
# Ya da doğrudan g++ ile:
g++ -std=c++17 -O3 -Wall -Wextra -pthread -Isrc -Ithird_party \
    src/main.cpp src/geometry/BVH.cpp src/scene/Texture.cpp \
    src/scene/Scene.cpp src/renderer/Renderer.cpp third_party/tinyxml2.cpp \
    -o raytracer
```

### Seçenek B: `CMake`
```bash
mkdir build && cd build
cmake -DCMAKE_BUILD_TYPE=Release ..
cmake --build .
```

### Işın İzleyiciyi Çalıştırma
```bash
./raytracer scenes/example_scene.xml scenes/example_output.png
./raytracer scenes/benchmark_scene.xml scenes/benchmark_output.png

# Ölçüm ve canlı gösterim için isteğe bağlı bayraklar:
./raytracer scenes/benchmark_scene.xml output.png --threads 1
./raytracer scenes/benchmark_scene.xml output.png --threads 16 --no-bvh
./raytracer scenes/example_scene.xml output.png --instances-only
```

---

## 2. Mimari ve Matematiksel Gerçekleme

Tüm vektör, matris, ışın-üçgen kesişimi ve BVH hızlandırma rutinleri, harici bir matematik veya grafik kütüphanesi kullanılmadan sıfırdan yazılmıştır:

- **`src/math/Vec3.h` ve `src/math/Mat4.h`:**
  - 2B/3B vektör aritmetiği, nokta/vektörel çarpımlar, bileşen bazında yansıtma çarpımları ve ayna yansıması $`\mathbf{r} = \mathbf{d} - 2(\mathbf{d}\cdot\mathbf{n})\mathbf{n}`$.
  - Satır öncelikli $`4\times 4`$ matris: öteleme $`\mathbf{T}`$, ölçekleme $`\mathbf{S}`$, Rodrigues dönmesi $`\mathbf{R}(\theta, r_x, r_y, r_z)`$, devrik ve kısmi pivotlamalı, çift duyarlıklı Gauss-Jordan matris tersi ($`\mathbf{M}^{-1}`$).
- **`src/geometry/Triangle.h`:**
  - **Möller-Trumbore** ışın-üçgen kesişim algoritması; köşe normalleri ve $`(u,v)`$ doku koordinatları $`(1-u-v, u, v)`$ barisentrik ağırlıklarıyla interpole edilir.
  - Kesişim çözümü `double` ile yapılır. `float` kullanıldığında $`u, v`$'nin yuvarlama hatası $`|\mathbf{o} - \mathbf{v}_0| / |\text{kenar}|`$ oranıyla büyür (birkaç birim uzaktan bakılan küçük üçgenlerde ~$`10^3`$). Bu durumda iki üçgenin ortak kenarından geçen bir ışın ikisini de ıskalayabilir ve kapalı, ince bölünmüş bir ağda tek bir karanlık piksel olarak görünür. Barisentrik tolerans eklemek reddedildi: üçgenlerin üst üste binmesine yol açar, keskin kenarlarda sonuç hangi üçgenin önce test edildiğine bağlı olur ve BVH ile kaba kuvvet görüntüleri farklılaşır.
- **`src/geometry/Mesh.h` (Örnekleme ve Işın Dönüşümü):**
  - `<transformations>` içindeki dönüşümler soldan sağa çarpılır ($`\mathbf{M} = \mathbf{T}_1 \cdot \mathbf{R}_1 \cdot \mathbf{S}_1`$), böylece noktalara sağdan sola uygulanır.
  - Köşe tamponlarını kopyalamak yerine dünya ışınları temel ağın yerel koordinat sistemine dönüştürülür:
    ```math
    \mathbf{o}_{local} = \mathbf{M}^{-1} \begin{bmatrix} \mathbf{o}_{world} \\ 1 \end{bmatrix}, \quad \mathbf{d}_{local} = \mathbf{M}^{-1} \begin{bmatrix} \mathbf{d}_{world} \\ 0 \end{bmatrix}
    ```
    Burada $`\mathbf{d}_{local}`$ bilerek **normalize edilmez**; böylece kesişim parametresi $`t`$ yerel ve dünya uzayında aynı kalır.
  - Dünya uzayındaki kesişim noktası ve normal şöyle hesaplanır:
    ```math
    \mathbf{p}_{world} = \mathbf{o}_{world} + t\mathbf{d}_{world}, \quad \mathbf{n}_{world} = \text{normalize}\big((\mathbf{M}^{-1})^T \mathbf{n}_{local}\big)
    ```
- **Çift Taraflı Normal Yönlendirme (`src/renderer/Renderer.cpp`):**
  - Işın bir üçgenin arka yüzüne çarparsa ($`\mathbf{n} \cdot \mathbf{v} < 0`$) yüzey normali ters çevrilir ($`\mathbf{n} \leftarrow -\mathbf{n}`$). Böylece gölgelendirme ve gölge/yansıma ışını başlangıç kaydırmaları ($`\mathbf{o}' = \mathbf{p} + \epsilon \mathbf{n}`$) her zaman gelen ışının yarıküresine bakar.
- **Üçgen Yönlü Işıklar (`src/renderer/Renderer.cpp`):**
  - Yayılma yönü $`\mathbf{d}_{light} = \text{normalize}\big((\mathbf{v}_1-\mathbf{v}_2)\times(\mathbf{v}_1-\mathbf{v}_3)\big)`$; yani ışığın hangi yöne parladığını köşe sırası belirler. Gölgelendirmede mesafe zayıflaması olmadan $`\mathbf{L} = -\mathbf{d}_{light}`$ kullanılır.
  - Şartnamede belirtildiği gibi ışık, $`\mathbf{d}_{light}`$ yönünde **tüm** yüzey noktalarına ulaşır: üçgenin köşeleri aydınlatılan bir bölge değil, yalnızca yön tanımlar. Gölge ışını $`\mathbf{p} + t\mathbf{L}`$ ($`t \in (0, \infty)`$) herhangi bir geometriye çarparsa nokta gölgededir.
- **Sahne formatı uzantısı (`src/scene/Scene.cpp`):** bir `<mesh>` isteğe bağlı olarak kendi `<transformations>` öğesini taşıyabilir (`<instance>` ile aynı sözdizimi). Şartname sahneleri bunu kullanmadığı için etkilenmez.

---

## 3. Sınırlayıcı Hacim Hiyerarşisi (BVH) Yapısı ve Gezinme Algoritması

### Oluşturma (`src/geometry/BVH.cpp`)
1. **Her Temel Ağ için Yerel Uzayda Oluşturma:** Her `<mesh>` kendi BVH'sini yerel uzayda bir kez oluşturur. Aynı `<basemeshid>`'ye başvuran tüm `<instance>` nesneleri geometriyi kopyalamadan aynı BVH'yi yeniden kullanır. Her `RenderObject`, hızlı dünya uzayı elemesi için yerel kök AABB'nin dönüştürülmüş 8 köşesinden bir dünya uzayı AABB'si (`worldBounds`) de önceden hesaplar.
2. **Bitişik Dizi Gösterimi:** Düğümler (`BVHNode`) önbellek yerelliği için düz bir `std::vector<BVHNode>` içinde tutulur.
3. **Yukarıdan Aşağı Özyinelemeli Bölümleme:**
   - `[start, end)` aralığındaki üçgenler için çevreleyen Eksen Hizalı Sınırlayıcı Kutu (`bbox`) ve ağırlık merkezi kutusu (`centroidBox`) hesaplanır.
   - Üçgen sayısı $`\le 4`$ ise (ya da ağaç derinliği `MAX_TREE_DEPTH = 48`'e ulaşırsa) yaprak düğüm oluşturulur.
   - Aksi halde `centroidBox`'ın en uzun ekseni ($`x, y`$ veya $`z`$) seçilir. Üçgenler uzaysal orta nokta etrafında bölünür (`std::partition`); tüm ağırlık merkezleri bir tarafa düşerse medyan bölmeye (`std::nth_element`) geçilir.

### Gezinme (`BVH::intersect`)
1. **NaN Güvenli Kay-Kajiya Slab Yöntemi (`AABB::intersect`):** $`\mathbf{d}_{inv}`$, `AABB::safeInvDirection` ile önceden hesaplanır (eksene paralel sıyıran ışınlarda IEEE-754 `0 * inf = NaN` oluşmasın diye sıfıra yakın yön bileşenleri $`\pm 10^{-20}`$'ye sabitlenir) ve üç slab boyunca $`[t_{enter}, t_{exit}]`$ hesaplanır.
2. **Önden Arkaya Sıralı, Yinelemeli Yığın Gezinmesi:**
   - Özyineleme maliyetinden kaçınmak için sınır kontrollü, sabit boyutlu bir yığın (`int stack[128]`) kullanılır.
   - Bir iç düğümün iki çocuğu da ışınla kesişirse giriş mesafeleri `tNearLeft` ve `tNearRight` karşılaştırılır. **Uzak** çocuk yığına önce itilir, böylece **yakın** çocuk önce çekilip test edilir.
   - Daha yakın bir üçgen kesişimi bulunduğu anda `closestSoFar` küçülür ve uzak alt ağaçlar erkenden budanır.

---

## 4. Çalışma Süresi Ölçümleri ve Performans Karşılaştırmaları

### Farklı Üçgen Sayılarında Kontrollü Ölçüm
**BVH hızlandırmasının** ve **çok iş parçacığının** etkisini ayırmak için üç ölçüm sahnesi de **aynı kamera, ışıklar, malzemeler, çözünürlük (`800×600`) ve en fazla yansıma derinliğini (`depth = 4`)** kullanır; yalnızca temel ağın bölünme yoğunluğu değişir. Temel ağ, burgulu beş loblu bir "yıldız mücevher"dir (küre üzerinde $`\rho = R\,(1 + 0.25\sin\phi\cos 5(\theta + 1.2\cos\phi))`$, `python tools/gen_bench_scenes.py` ile üretilir). Aşağıdaki tüm BVH süreleri aynı release ikilisinde (16 çekirdekli makine) **art arda 3 çalıştırmanın medyanıdır**; sahne yükleme 6 BVH çalıştırmasının medyanıdır; kaba kuvvet hücreleri tek çalıştırmadır (her biri saniyeler ile dakikalar sürer). Kaba kuvvet (`--no-bvh`) görüntüleri BVH görüntüleriyle bayt bayt aynıdır:

- **`scenes/bench_1k.xml`**: 402 benzersiz üçgen / **1.202 örneklenmiş üçgen**
- **`scenes/bench_10k.xml`**: 3.602 benzersiz üçgen / **10.802 örneklenmiş üçgen**
- **`scenes/benchmark_scene.xml`**: 12.802 benzersiz üçgen / **38.402 örneklenmiş üçgen**

| Sahne | Benzersiz / Örneklenmiş Üçgen | Sahne Yükleme + BVH Oluşturma (Medyan) | Kaba Kuvvet (1 İş Parçacığı) | Kaba Kuvvet (16 İş Parçacığı) | BVH (1 İş Parçacığı, Medyan) | BVH (16 İş Parçacığı, Medyan) | Saf BVH Hızlanması (16T - 16T) | Saf İş Parçacığı Hızlanması (BVH 1T - 16T) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `bench_1k.xml` | 402 / **1.202** | 7,0 ms | 15.725,0 ms (15,73 s) | 2.227,3 ms (2,23 s) | 436,0 ms (0,436 s) | **39,2 ms (0,039 s)** | **56,8×** | **11,11×** |
| `bench_10k.xml` | 3.602 / **10.802** | 42,4 ms | 163.641,0 ms (163,64 s) | 24.803,6 ms (24,80 s) | 469,1 ms (0,469 s) | **56,3 ms (0,056 s)** | **440,8×** | **8,34×** |
| `benchmark_scene.xml` | 12.802 / **38.402** | 146,5 ms | 508.766,0 ms (8,48 dk) | 89.582,3 ms (89,58 s) | 464,4 ms (0,464 s) | **55,6 ms (0,056 s)** | **1.610,1×** | **8,35×** |

Tüm hücreler doğrudan ölçülmüştür.

**Temel Gözlemler:**
1. **BVH Ölçeklenmesi ve Kaba Kuvvetin Doğrusal $`O(N)`$ Ölçeklenmesi:** Örneklenmiş üçgen sayısını **$`32\times`$** artırmak (1.202'den 38.402'ye) 16 iş parçacıklı kaba kuvvet süresini **$`40,2\times`$** artırır (`2,23 s` $`\rightarrow`$ `89,58 s`), yani kabaca doğrusal. 16 iş parçacıklı BVH süresi ise yalnızca **$`1,42\times`$** artar (`39,2 ms` $`\rightarrow`$ `55,6 ms`); bu, logaritmik BVH gezinme maliyetiyle uyumludur (kalan süreye piksel başı gölgelendirme ve gölge ışınları hâkimdir).
2. **Saf BVH Hızlanması (sabit iş parçacığı sayısında):** `bench_10k.xml` üzerinde BVH, tek iş parçacıklı çizimi **$`348,8\times`$** (`163.641 ms` $`\rightarrow`$ `469,1 ms`), 16 iş parçacıklı çizimi **$`440,8\times`$** (`24.803,6 ms` $`\rightarrow`$ `56,3 ms`) hızlandırır. `benchmark_scene.xml` (38.402 üçgen) üzerinde BVH tek iş parçacığında **$`1.095,4\times`$** (`508.766 ms` $`\rightarrow`$ `464,4 ms`), 16 iş parçacığında **$`1.610,1\times`$** (`89.582 ms` $`\rightarrow`$ `55,6 ms`) hızlanma sağlar.
3. **Saf Çok İş Parçacığı Hızlanması (sabit BVH ayarında):** BVH açıkken 1'den 16 iş parçacığına çıkmak, dinamik atomik satır zamanlaması (`std::atomic<int>`) sayesinde **$`8,34\times`$ ile $`11,11\times`$** arası hızlanma verir. Kaba kuvvet daha zayıf ölçeklenir (**$`5,68\times`$ ile $`7,06\times`$**).

### Büyük Sahneler: 20 Milyon Üçgenli Deniz Kabuğu Örnekleme Stres Testi ve Satranç Oyun Sonu
`python tools/gen_instanced_scene.py scenes/instanced_20m.xml` ile üretilir (~93 MB XML, ~10 s). **1.000.000 üçgenli** tek bir temel ağ (logaritmik helis-spiral boyunca süpürülen bir çember; her tur başına tüm uzunluklar aynı oranda büyür, sırtlı spiral bir deniz kabuğu) bir kez saklanır. `<mesh>`'in kendisi ve **19 `<instance>`** (her biri kendi ötelemesi, keyfi eksenli dönmesi ve eşit olmayan ölçeklemesiyle) bu ağa başvurur. Böylece **20.000.002 üçgen** çizilir (2 üçgenli zemin dahil), ama bellekte yalnızca **tek bir 1M üçgenli BVH** oluşturulur ve tutulur.

Tüm değerler 3 çalıştırmanın medyanıdır:

| Sahne | Çizilen Üçgen | Çözünürlük / Derinlik | Sahne Yükleme + BVH Oluşturma | BVH (1 İş Parçacığı) | BVH (16 İş Parçacığı) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| `instanced_20m.xml` | **20.000.002** | 1280×720 / 3 | 9,7 s | 1.898 ms | **196 ms** |
| `chess.xml` | 214.066 | 1280×720 / 4 | 1,3 s | 1.609 ms | **178 ms** |

Sahne yüklemesine BVH oluşturma değil, XML ayrıştırma hâkimdir (20M sahnesinin dosyası 93 MB).

### Şartname Örnek Sahnesi (`scenes/example_scene.xml`)
- **Çözünürlük:** `800×800`, **En Fazla Derinlik:** `6`, **Üçgen:** 12 benzersiz / 24 örneklenmiş
- XML, şartnamenin 4. bölümündeki örneğin birebir aynısıdır ($`y = 5`$'teki küçük ışık üçgeni dahil; bu üçgen yalnızca $`\mathbf{d}_{light} = (0,-1,0)`$ yönünü tanımlar).
- **Sahne Yükleme + BVH Oluşturma (Medyan):** `1,1 ms` | **Çizim Süresi (3 çalıştırmanın medyanı):** `39,6 ms` (1 iş parçacığı), `5,8 ms` (16 iş parçacığı)

---

## 5. Çizilmiş Test Sahneleri

`chess.xml` ve `instanced_20m.xml` büyük dosyalardır (8 MB / 93 MB) ve bu depoya dahil değildir; `python tools/gen_chess_scene.py scenes/chess.xml` ve `python tools/gen_instanced_scene.py scenes/instanced_20m.xml` ile yeniden üretebilirsiniz.

**`scenes/example_output.png`**: şartnamenin 4. bölümündeki örnek sahne.

![Şartname örnek sahnesi](scenes/example_output.png)

**`scenes/benchmark_output.png`**: 38.402 örneklenmiş üçgenli ölçüm sahnesi (burgulu beş loblu "yıldız mücevher" temel ağı ve iki döndürülmüş, ölçeklenmiş örneği); nokta ışıklar, üçgen yönlü ışık, sert gölgeler, özyinelemeli ayna yansımaları ve bilineer doku karışımı.

![Ölçüm sahnesi](scenes/benchmark_output.png)

**`scenes/chess.png`**: satranç oyun sonu, 214.066 çizilen üçgen. Piyon, kale, fil ve şah dönel yüzeylerdir (y ekseni etrafında süpürülen 2B bir profil; normaller profilden gelir, keskin kenarlarda normaller ayrılır). Her taş türü tek bir `<mesh>`'tir; diğer taşlar öteki rengin malzemesiyle ötelenmiş `<instance>`'lardır. Fildişi, parlak abanoz (ayna 0,3) ve altın malzemeler, 2 nokta ışık + üçgen yönlü ışık, aynalı tahtada 8×8 dama dokusu (süreler 4. bölümde).

![Satranç oyun sonu](scenes/chess.png)

**`scenes/instanced_20m.png`**: 20M üçgenli örneklenmiş deniz kabuğu sahnesi (alçak üçgen yönlü ışık, eşit olmayan ölçeklenmiş ve eğik örnekler, dokulu ayna zemin).

![20M üçgenli örnekleme sahnesi](scenes/instanced_20m.png)

## Lisans

MIT, bkz. [LICENSE](LICENSE). `third_party/` kendi lisanslarını korur: stb_image / stb_image_write (kamu malı / MIT) ve tinyxml2 (zlib).
