"""
CATIA V5 (.stl) -> Blender 3B Hurda Düşüş ve Sıkışma Simülasyonu
-----------------------------------------------------------------
Kullanım:
1. CATIA V5'ten Kalıp/Hurda Tavasını (sabit) ve Hurda Parçasını (hareketli)
   aynı montaj koordinat sisteminde ayrı ayrı .stl olarak dışa aktarın.
2. Aşağıdaki KULLANICI AYARLARI bölümündeki dosya yollarını güncelleyin.
3a. Arayüzden: Blender -> Scripting sekmesi -> Open -> bu dosya -> Run Script
3b. Komut satırından (önerilen, arayüzü kilitlemez):
       blender --background --python hurda_simulasyon.py

Blender 5.x uyumluluğu (5.3.0 ile test edildi):
- VSE: sequence_editor.strips, new_effect(..., length=...)
- Video çıktısı: image_settings.media_type = "VIDEO" -> file_format = "FFMPEG"
- TextStrip: alignment_x
- Render motoru: BLENDER_EEVEE (4.2-4.4'teki BLENDER_EEVEE_NEXT de desteklenir)

Fizik modeli notları:
- hurda.stl içindeki her bağımsız kabuk (shell) AYRI bir hurda parçası olarak
  simüle edilir (kesilen hurdalar birbirine kaynaklı değildir).
- CATIA'dan yüzey (kalınlıksız) olarak gelen hurda, SAC_KALINLIGI_MM kalınlığında
  küçük konveks hücrelerden oluşan COMPOUND çarpışma gövdesine çevrilir.
  Kalınlıksız MESH-MESH çarpışması Bullet'te delip geçme / fırlama üretir.
"""

import os
import math
import struct
import time
import bpy
import bmesh
from mathutils import Vector, Matrix

# ==============================================================================
# 1. KULLANICI AYARLARI (BURAYI KENDİ DOSYALARINIZA GÖRE DÜZENLEYİN)
# ==============================================================================
ANA_KLASOR = r"C:\hurda_analiz"
# Komut satırından farklı klasörde çalıştırmak için: HURDA_ANALIZ_KLASORU ortam değişkeni
ANA_KLASOR = os.environ.get("HURDA_ANALIZ_KLASORU", ANA_KLASOR)

KALIP_STL = os.path.join(ANA_KLASOR, "kalip_tava.stl")   # Sabit kalıp + hurda tavası
HURDA_STL = os.path.join(ANA_KLASOR, "hurda.stl")        # Düşecek hurda parça(lar)ı
CIKTI_KLASORU = os.path.join(ANA_KLASOR, "cikti")        # Render ve MP4 çıktı klasörü

STL_BIRIMI_MM = True             # CATIA V5 varsayılanı mm'dir (True bırakın)
SURTUNME_KATSAYISI = 0.20        # Sürtünme katsayısı (Bullet tek katsayı kullanır)
TAVA_EGIMI_DERECE = 20.0         # Bilgi kartında gösterilecek tava eğim açısı

# Hurda malzeme/kütle
SAC_KALINLIGI_MM = 1.0           # !!! VARSAYIM: STL yüzey olarak gelirse kullanılacak sac kalınlığı
SAC_YOGUNLUGU_KG_M3 = 7850.0     # Çelik
HURDA_KUTLE_KG = None            # None: alan x kalınlık x yoğunluktan hesaplanır.
                                 # Sayı verilirse toplam kütle parçalara alan oranında dağıtılır.
MIN_PARCA_ALANI_CM2 = 2.0        # Bundan küçük kabuklar (döküntü üçgenler) yok sayılır
CARPISMA_HUCRE_MM = 50.0         # Hurdayı bölen konveks hücre boyu (küçük = hassas, yavaş)
CARPISMA_PAYI_MM = 0.5           # Bullet collision margin
NORMAL_GRUP_HASSASIYETI = 2      # Hücreyi yüzey yönüne göre bölme (2 ≈ 30° adım; 0 = kapalı)

SIMULASYON_SURESI_SN = 3.5       # Fizik simülasyonu süresi (saniye)
FPS = 30                         # Saniyedeki kare sayısı
FIZIK_ALT_ADIM = 60              # substeps_per_frame (60 x 30 fps = 1800 Hz)
COZUCU_ITERASYON = 30            # solver_iterations
YAVAS_CEKIM_CARPANI = 0.25       # Video oynatma hızı (çıktı fps = FPS x çarpan, en az 8)
SIKISMA_HIZ_ESIGI_MS = 0.06      # Bu hızın (m/s) altına düşüp kalırsa sıkışma sayılır
SIKISMA_SURE_ESIGI_KARE = 15     # Ardışık kaç kare eşik altında kalırsa takıldı sayılır
TAHLIYE_PAYI_MM = 30.0           # Parça kalıp sınır kutusunun bu kadar dışına çıkınca "tahliye"

RENDER_MOTORU = "EEVEE"          # "EEVEE" (GPU'lu PC), "WORKBENCH" (en hızlı), "CYCLES"
RENDER_MOTORU = os.environ.get("HURDA_RENDER_MOTORU", RENDER_MOTORU)

TEST_MODU_HIZLI_RENDER = False   # True yaparsanız düşük çözünürlükte hızlı önizleme alır
if os.environ.get("HURDA_TEST_MODU") in ("0", "1"):
    TEST_MODU_HIZLI_RENDER = os.environ["HURDA_TEST_MODU"] == "1"
SADECE_FIZIK = os.environ.get("HURDA_SADECE_FIZIK") == "1"   # Tanı için: render alma

VSE_SAHNE_ADI = "VSE_Kompozit"


# ==============================================================================
# 2. YARDIMCI FONKSİYONLAR (CONTEXT HATASINA KARŞI BAĞIMSIZ)
# ==============================================================================
def sahneyi_temizle():
    """Pencere ve Scripting arayüzünü bozmadan sahnedeki tüm objeleri temizler."""
    scene = bpy.context.scene
    # Önceki çalıştırmadan kalan VSE sahnesi (.001 kopyaları oluşmasın)
    for s in list(bpy.data.scenes):
        if s.name.startswith(VSE_SAHNE_ADI) and s != scene:
            bpy.data.scenes.remove(s)

    if scene.rigidbody_world:
        try:
            with bpy.context.temp_override(scene=scene):
                bpy.ops.rigidbody.world_remove()
        except Exception:
            pass

    for obj in list(bpy.data.objects):
        bpy.data.objects.remove(obj, do_unlink=True)
    for koleksiyon in (bpy.data.meshes, bpy.data.materials, bpy.data.cameras,
                       bpy.data.lights, bpy.data.curves):
        for veri in list(koleksiyon):
            koleksiyon.remove(veri)
    for c in list(bpy.data.collections):
        if c.name.startswith("Hurda_Carpisma"):
            bpy.data.collections.remove(c)


def _stl_oku_saf_python(dosya_yolu):
    """Hem Binary hem ASCII STL dosyalarını context gerektirmeden okur."""
    with open(dosya_yolu, "rb") as f:
        veri = f.read()

    if len(veri) < 84:
        raise ValueError(f"Geçersiz STL dosyası: {dosya_yolu}")

    ucgen_sayisi = struct.unpack("<I", veri[80:84])[0]
    beklenen_boyut = 84 + ucgen_sayisi * 50

    noktalar = []
    yuzeyler = []

    if len(veri) == beklenen_boyut and ucgen_sayisi > 0:
        offset = 84
        for _ in range(ucgen_sayisi):
            vals = struct.unpack_from("<12fH", veri, offset)
            idx = len(noktalar)
            noktalar.extend((vals[3:6], vals[6:9], vals[9:12]))
            yuzeyler.append((idx, idx + 1, idx + 2))
            offset += 50
    else:
        metin = veri.decode("utf-8", errors="ignore").splitlines()
        gecici = []
        for satir in metin:
            s = satir.strip()
            if s.startswith("vertex "):
                parcalar = s.split()
                if len(parcalar) >= 4:
                    gecici.append((float(parcalar[1]), float(parcalar[2]), float(parcalar[3])))
                    if len(gecici) == 3:
                        idx = len(noktalar)
                        noktalar.extend(gecici)
                        yuzeyler.append((idx, idx + 1, idx + 2))
                        gecici = []

    return noktalar, yuzeyler


def stl_mesh_olustur(dosya_yolu, isim):
    """STL'i okur, mm->m çevirir, çakışık köşeleri birleştirir ve Mesh döndürür."""
    if not os.path.exists(dosya_yolu):
        raise FileNotFoundError(f"STL dosyası bulunamadı: {dosya_yolu}")

    noktalar, yuzeyler = _stl_oku_saf_python(dosya_yolu)
    if not noktalar or not yuzeyler:
        raise ValueError(f"STL dosyasından geometri okunamadı: {dosya_yolu}")

    mesh = bpy.data.meshes.new(name=f"{isim}_Mesh")
    mesh.from_pydata(noktalar, [], yuzeyler)
    if STL_BIRIMI_MM:
        mesh.transform(Matrix.Scale(0.001, 4))

    # STL her üçgeni ayrı köşelerle yazar -> topolojiyi kur (1 µm tolerans)
    bm = bmesh.new()
    bm.from_mesh(mesh)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-6)
    bm.to_mesh(mesh)
    bm.free()
    mesh.update()
    return mesh


def obje_olustur(isim, mesh, koleksiyon=None):
    obje = bpy.data.objects.new(isim, mesh)
    (koleksiyon or bpy.context.scene.collection).objects.link(obje)
    return obje


def kabuklara_ayir(mesh):
    """Mesh'i bağımsız kabuklara (connected components) ayırır.
    Her kabuk için (yüz_listesi[ (v1,v2,v3)... ] , alan_m2, kapali_mi) döndürür."""
    bm = bmesh.new()
    bm.from_mesh(mesh)
    bm.faces.ensure_lookup_table()
    etiket = {}
    kabuklar = []
    for f in bm.faces:
        if f.index in etiket:
            continue
        kid = len(kabuklar)
        yigin = [f]
        etiket[f.index] = kid
        uyeler = []
        while yigin:
            x = yigin.pop()
            uyeler.append(x)
            for e in x.edges:
                for y in e.link_faces:
                    if y.index not in etiket:
                        etiket[y.index] = kid
                        yigin.append(y)
        ucgenler = [tuple(v.co.copy() for v in ff.verts) for ff in uyeler]
        alan = sum(ff.calc_area() for ff in uyeler)
        kapali = all(e.is_manifold for ff in uyeler for e in ff.edges)
        kabuklar.append((ucgenler, alan, kapali))
    bm.free()
    return kabuklar


def ucgenlerden_mesh(isim, ucgenler, merkez):
    noktalar, yuzeyler = [], []
    for tri in ucgenler:
        i = len(noktalar)
        noktalar.extend([tuple(v - merkez) for v in tri])
        yuzeyler.append(tuple(range(i, i + len(tri))))
    mesh = bpy.data.meshes.new(isim)
    mesh.from_pydata(noktalar, [], yuzeyler)
    bm = bmesh.new()
    bm.from_mesh(mesh)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-6)
    bm.to_mesh(mesh)
    bm.free()
    mesh.update()
    return mesh


def konveks_hucreler(ucgenler, merkez, hucre_m, kalinlik_m):
    """Yüzey hurdayı hücrelere böler; her hücreyi kalınlık verip konveks gövdeye çevirir.
    Koordinatlar 'merkez'e göre yereldir."""
    hucreler = {}
    for tri in ucgenler:
        c = (tri[0] + tri[1] + tri[2]) / 3.0
        n = (tri[1] - tri[0]).cross(tri[2] - tri[0])
        if n.length < 1e-12:
            continue
        n.normalize()
        # Yüzey yönüne göre de grupla: kalıp kenarına sarılan L/büküm bölgeleri tek bir
        # konveks gövdede birleşirse gövde kalıp köşesine GÖMÜLÜ başlar ve fırlama yapar.
        yon = tuple(int(round(a * NORMAL_GRUP_HASSASIYETI)) for a in n)
        for a in yon:                       # +n ve -n aynı grup (STL normal yönü tutarsız olabilir)
            if a != 0:
                if a < 0:
                    yon = tuple(-b for b in yon)
                break
        anahtar = (math.floor(c.x / hucre_m), math.floor(c.y / hucre_m), math.floor(c.z / hucre_m), yon)
        hucreler.setdefault(anahtar, []).append(tri)

    govdeler = []
    for anahtar, tris in hucreler.items():
        noktalar = []
        for tri in tris:
            n = (tri[1] - tri[0]).cross(tri[2] - tri[0])
            if n.length < 1e-12:
                continue
            n.normalize()
            for v in tri:
                noktalar.append(v - merkez + n * (kalinlik_m * 0.5))
                noktalar.append(v - merkez - n * (kalinlik_m * 0.5))
        if len(noktalar) < 4:
            continue
        bm = bmesh.new()
        for p in noktalar:
            bm.verts.new(p)
        bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-6)
        try:
            bmesh.ops.convex_hull(bm, input=bm.verts, use_existing_faces=False)
        except Exception:
            bm.free()
            continue
        # İç (gövdeye ait olmayan) köşeleri temizle
        bmesh.ops.delete(bm, geom=[v for v in bm.verts if not v.link_faces], context="VERTS")
        if len(bm.faces) < 4:
            bm.free()
            continue
        govdeler.append(bm)
    return govdeler


def malzeme_ata(obje, isim, renk_rgba, metallic=0.3, roughness=0.45):
    mat = bpy.data.materials.new(name=isim)
    # Blender 5.x'te malzemeler her zaman node kullanır; eski sürümler için aç
    if bpy.app.version < (5, 0, 0):
        mat.use_nodes = True
    mat.diffuse_color = renk_rgba          # Workbench / viewport rengi
    if mat.node_tree:
        bsdf = mat.node_tree.nodes.get("Principled BSDF")
        if bsdf:
            bsdf.inputs["Base Color"].default_value = renk_rgba
            bsdf.inputs["Metallic"].default_value = metallic
            bsdf.inputs["Roughness"].default_value = roughness
    obje.data.materials.append(mat)
    obje.color = renk_rgba


def sinir_kutusu(objeler):
    bpy.context.view_layer.update()
    koseler = [o.matrix_world @ Vector(c) for o in objeler for c in o.bound_box]
    min_v = Vector((min(v.x for v in koseler), min(v.y for v in koseler), min(v.z for v in koseler)))
    max_v = Vector((max(v.x for v in koseler), max(v.y for v in koseler), max(v.z for v in koseler)))
    return min_v, max_v


def bakis_yonune_hizala(kamera_obje, hedef_nokta):
    yon = hedef_nokta - kamera_obje.location
    rot_quat = yon.to_track_quat("-Z", "Y")
    kamera_obje.rotation_euler = rot_quat.to_euler()


def kamerayi_sigdir(kamera_obje, min_v, max_v, en_boy_orani, pay=1.10):
    """Kamerayı bakış yönünü koruyarak sınır kutusunun 8 köşesini kadraja sığdırır."""
    bpy.context.view_layer.update()
    kam = kamera_obje.data
    koseler = [Vector((x, y, z)) for x in (min_v.x, max_v.x)
               for y in (min_v.y, max_v.y) for z in (min_v.z, max_v.z)]
    inv = kamera_obje.matrix_world.inverted()
    yerel = [inv @ k for k in koseler]
    xs = [p.x for p in yerel]
    ys = [p.y for p in yerel]
    # Kadrajı kutunun izdüşüm merkezine kaydır
    kayma = kamera_obje.matrix_world.to_3x3() @ Vector(((max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2, 0))
    kamera_obje.location = kamera_obje.location + kayma
    bpy.context.view_layer.update()
    inv = kamera_obje.matrix_world.inverted()
    yerel = [inv @ k for k in koseler]
    if kam.type == "ORTHO":
        gen = max(p.x for p in yerel) - min(p.x for p in yerel)
        yuk = max(p.y for p in yerel) - min(p.y for p in yerel)
        kam.sensor_fit = "HORIZONTAL"
        kam.ortho_scale = max(gen, yuk * en_boy_orani) * pay
    else:
        kam.sensor_fit = "HORIZONTAL"
        tan_x = (kam.sensor_width / 2) / kam.lens
        tan_y = tan_x / en_boy_orani
        geri = 0.0
        for p in yerel:
            derinlik = -p.z
            gerek = max(abs(p.x) / tan_x, abs(p.y) / tan_y) * pay - derinlik
            geri = max(geri, gerek)
        geri_yon = kamera_obje.matrix_world.to_3x3() @ Vector((0, 0, 1))
        kamera_obje.location = kamera_obje.location + geri_yon * geri
    kam.clip_start = 0.01
    kam.clip_end = 200.0


# ==============================================================================
# 3. FİZİK KURULUMU VE SİMÜLASYON
# ==============================================================================
def hurda_parcalarini_olustur(scene):
    """hurda.stl'i parçalara ayırır; her parça için görsel obje + compound çarpışma
    gövdesi kurar. [(parca_obje, alan_m2), ...] döndürür."""
    ham = stl_mesh_olustur(HURDA_STL, "Hurda_Ham")
    kabuklar = kabuklara_ayir(ham)
    bpy.data.meshes.remove(ham)

    kalinlik = SAC_KALINLIGI_MM / 1000.0
    hucre = CARPISMA_HUCRE_MM / 1000.0
    carpisma_kol = bpy.data.collections.new("Hurda_Carpisma")
    scene.collection.children.link(carpisma_kol)

    gecerli = [(u, a, k) for (u, a, k) in kabuklar if a * 1e4 >= MIN_PARCA_ALANI_CM2]
    atilan = len(kabuklar) - len(gecerli)
    print(f"hurda.stl: {len(kabuklar)} kabuk bulundu, {len(gecerli)} parça simüle edilecek"
          f" ({atilan} küçük döküntü kabuk yok sayıldı, alan < {MIN_PARCA_ALANI_CM2} cm²)")

    toplam_alan = sum(a for _, a, _ in gecerli)
    parcalar = []
    # Büyükten küçüğe sırala -> Hurda_1 her zaman ana parça olsun
    for i, (ucgenler, alan, kapali) in enumerate(sorted(gecerli, key=lambda x: -x[1]), start=1):
        isim = f"Hurda_{i}"
        tum = [v for tri in ucgenler for v in tri]
        merkez = sum(tum, Vector()) / len(tum)
        mesh = ucgenlerden_mesh(f"{isim}_Mesh", ucgenler, merkez)
        parca = obje_olustur(isim, mesh)
        parca.location = merkez
        if not kapali:
            # Yüzey olarak gelmiş: görselde de sac kalınlığı ver
            mod = parca.modifiers.new("SacKalinligi", "SOLIDIFY")
            mod.thickness = kalinlik
            mod.offset = 0.0

        if HURDA_KUTLE_KG is None:
            kutle = alan * kalinlik * SAC_YOGUNLUGU_KG_M3 if not kapali else \
                abs(mesh_hacmi(mesh)) * SAC_YOGUNLUGU_KG_M3
        else:
            kutle = HURDA_KUTLE_KG * alan / toplam_alan
        kutle = max(kutle, 0.005)

        # Compound çarpışma gövdesi: konveks hücreler parçanın çocukları olur
        govdeler = konveks_hucreler(ucgenler, merkez, hucre, kalinlik)
        for j, bm in enumerate(govdeler):
            cm = bpy.data.meshes.new(f"{isim}_C{j:03d}")
            bm.to_mesh(cm)
            bm.free()
            cocuk = obje_olustur(f"{isim}_C{j:03d}", cm, carpisma_kol)
            cocuk.parent = parca
            cocuk.hide_render = True
            cocuk.display_type = "WIRE"

        parcalar.append((parca, alan, kutle, len(govdeler), kapali))
        print(f"  {isim}: alan={alan * 1e4:.0f} cm², {'katı' if kapali else 'yüzey'}, "
              f"kütle={kutle:.2f} kg, konveks hücre={len(govdeler)}")
    return parcalar


def baslangic_girisimi_kontrol(kalip, parcalar):
    """t=0'da kalıba gömülü konveks hücre var mı? (fırlama/patlamanın 1 numaralı nedeni)"""
    from mathutils.bvhtree import BVHTree
    bpy.context.view_layer.update()
    dg = bpy.context.evaluated_depsgraph_get()
    kalip_bvh = BVHTree.FromObject(kalip, dg)
    kalip_mw_inv = kalip.matrix_world.inverted()
    toplam = 0
    for parca, *_ in parcalar:
        gomulu = 0
        for c in parca.children:
            m = c.data
            noktalar = [kalip_mw_inv @ (c.matrix_world @ v.co) for v in m.vertices]
            bvh = BVHTree.FromPolygons(noktalar, [tuple(p.vertices) for p in m.polygons])
            if kalip_bvh.overlap(bvh):
                gomulu += 1
        toplam += gomulu
        print(f"  {parca.name}: başlangıçta kalıpla kesişen konveks hücre = {gomulu}/{len(parca.children)}")
    if toplam:
        print("  UYARI: Başlangıç girişimi var; hurda STL konumunu veya CARPISMA_HUCRE_MM'i kontrol edin.")
    return toplam


def mesh_hacmi(mesh):
    bm = bmesh.new()
    bm.from_mesh(mesh)
    h = bm.calc_volume(signed=True)
    bm.free()
    return h


def rigid_body_ekle(scene, obje):
    with bpy.context.temp_override(scene=scene, active_object=obje, selected_objects=[obje],
                                   object=obje):
        bpy.ops.rigidbody.object_add()
    return obje.rigid_body


def fizik_kur(scene, kalip, parcalar):
    if not scene.rigidbody_world:
        with bpy.context.temp_override(scene=scene):
            bpy.ops.rigidbody.world_add()
    rbw = scene.rigidbody_world
    rbw.substeps_per_frame = FIZIK_ALT_ADIM
    rbw.solver_iterations = COZUCU_ITERASYON
    rbw.time_scale = 1.0
    rbw.use_split_impulse = True        # Temas düzeltmesinde fırlamayı (enerji eklenmesini) önler
    toplam_kare = scene.frame_end
    rbw.point_cache.frame_start = 1
    rbw.point_cache.frame_end = toplam_kare

    marj = CARPISMA_PAYI_MM / 1000.0

    # Kalıp / Tava -> Sabit (PASSIVE) MESH çarpışması (kapalı katı, statik BVH güvenilir)
    rb = rigid_body_ekle(scene, kalip)
    rb.type = "PASSIVE"
    rb.collision_shape = "MESH"
    rb.mesh_source = "BASE"
    rb.friction = SURTUNME_KATSAYISI
    rb.restitution = 0.08
    rb.use_margin = True
    rb.collision_margin = marj

    for parca, _alan, kutle, _n, _k in parcalar:
        rb = rigid_body_ekle(scene, parca)
        rb.type = "ACTIVE"
        rb.collision_shape = "COMPOUND"
        rb.mass = kutle
        rb.friction = SURTUNME_KATSAYISI
        rb.restitution = 0.12
        rb.linear_damping = 0.02
        rb.angular_damping = 0.05
        rb.use_deactivation = False
        for cocuk in parca.children:
            crb = rigid_body_ekle(scene, cocuk)
            crb.type = "ACTIVE"
            crb.collision_shape = "CONVEX_HULL"
            crb.friction = SURTUNME_KATSAYISI
            crb.restitution = 0.12
            crb.use_margin = True
            crb.collision_margin = marj
    return rbw


def hareketi_analiz_et(scene, parcalar, kalip_min, kalip_max):
    """Kare kare konum/hız; parça bazında tahliye ve sıkışma tespiti."""
    toplam_kare = scene.frame_end
    pay = TAHLIYE_PAYI_MM / 1000.0
    sonuc = {p.name: {"konum": [], "hiz": [], "tahliye_kare": None, "sikisma_kare": None,
                      "sikisma_hiz": None, "esik": 0, "max_hiz": 0.0}
             for p, *_ in parcalar}

    for f in range(1, toplam_kare + 1):
        scene.frame_set(f)
        for p, *_ in parcalar:
            r = sonuc[p.name]
            pos = p.matrix_world.translation.copy()
            v = (pos - r["konum"][-1]).length * FPS if r["konum"] else 0.0
            r["konum"].append(pos)
            r["hiz"].append(v)
            r["max_hiz"] = max(r["max_hiz"], v)
            if r["tahliye_kare"] is None and (
                    pos.z < kalip_min.z - pay or
                    pos.x < kalip_min.x - pay or pos.x > kalip_max.x + pay or
                    pos.y < kalip_min.y - pay or pos.y > kalip_max.y + pay):
                r["tahliye_kare"] = f
            if r["tahliye_kare"] is None and f > 10 and v < SIKISMA_HIZ_ESIGI_MS:
                r["esik"] += 1
                if r["esik"] >= SIKISMA_SURE_ESIGI_KARE and r["sikisma_kare"] is None:
                    r["sikisma_kare"] = f - SIKISMA_SURE_ESIGI_KARE + 1
                    # Durmadan hemen önceki hareket hızı
                    onceki = r["hiz"][max(0, r["sikisma_kare"] - 6):r["sikisma_kare"] - 1]
                    r["sikisma_hiz"] = max(onceki) if onceki else 0.0
            else:
                r["esik"] = 0
                if r["sikisma_kare"] is not None and r["tahliye_kare"] is None and v > 3 * SIKISMA_HIZ_ESIGI_MS:
                    # Durup tekrar hareket etti -> sıkışma değil, geçici duraklama
                    r["sikisma_kare"] = None
                    r["sikisma_hiz"] = None

    if os.environ.get("HURDA_IZ") == "1":           # Tanı: kare kare iz
        for f in range(0, toplam_kare, 3):
            satir = [f"t={f / FPS:4.2f}"]
            for p, *_ in parcalar:
                k = sonuc[p.name]["konum"][f]
                satir.append(f"{p.name}=({k.x * 1000:6.0f},{k.y * 1000:6.0f},{k.z * 1000:6.0f}) "
                             f"v={sonuc[p.name]['hiz'][f]:5.2f}")
            print("  ".join(satir))

    print("-" * 70)
    print("SİMÜLASYON SONUÇLARI (parça bazında)")
    for p, *_ in parcalar:
        r = sonuc[p.name]
        k0, kN = r["konum"][0], r["konum"][-1]
        print(f"[{p.name}] ilk konum (mm) = ({k0.x * 1000:.0f}, {k0.y * 1000:.0f}, {k0.z * 1000:.0f})  "
              f"son konum (mm) = ({kN.x * 1000:.0f}, {kN.y * 1000:.0f}, {kN.z * 1000:.0f})")
        print(f"[{p.name}] max hız = {r['max_hiz']:.2f} m/s, son hız = {r['hiz'][-1]:.3f} m/s")
        if r["tahliye_kare"]:
            print(f"[{p.name}] TAHLİYE: {(r['tahliye_kare'] - 1) / FPS:.2f} sn'de (kare {r['tahliye_kare']}) "
                  f"kalıp alanını terk etti, hız {r['hiz'][r['tahliye_kare'] - 1]:.2f} m/s")
        elif r["sikisma_kare"]:
            k = r["konum"][r["sikisma_kare"] - 1]
            print(f"[{p.name}] TAKILDI (kalıp alanında durdu): {(r['sikisma_kare'] - 1) / FPS:.2f} sn'de "
                  f"(kare {r['sikisma_kare']}), durma konumu (mm) = ({k.x * 1000:.0f}, {k.y * 1000:.0f}, {k.z * 1000:.0f}); "
                  f"durmadan önceki hız {r['sikisma_hiz']:.3f} m/s; toplam düşüş {(r['konum'][0].z - kN.z) * 1000:.0f} mm")
        else:
            print(f"[{p.name}] Simülasyon sonunda hâlâ hareket ediyor (süre yetersiz olabilir)")
        if r["max_hiz"] > 0.5 * 9.81 * SIMULASYON_SURESI_SN + 2.0:
            print(f"[{p.name}] UYARI: max hız serbest düşüş sınırının üzerinde -> çarpışma kararsızlığı şüphesi")
    print("-" * 70)
    return sonuc


def main():
    t_bas = time.time()
    print(f"Blender {bpy.app.version_string} | TEST_MODU={TEST_MODU_HIZLI_RENDER} | motor={RENDER_MOTORU}")
    os.makedirs(CIKTI_KLASORU, exist_ok=True)
    orto_klasor = os.path.join(CIKTI_KLASORU, "orto")
    izo_klasor = os.path.join(CIKTI_KLASORU, "izo")
    for k in (orto_klasor, izo_klasor):
        os.makedirs(k, exist_ok=True)
        for eski in os.listdir(k):            # eski karelerin karışmasını önle
            if eski.startswith("frame_") and eski.endswith(".png"):
                os.remove(os.path.join(k, eski))

    sahneyi_temizle()
    scene = bpy.context.scene
    scene.render.fps = FPS
    toplam_kare = int(round(SIMULASYON_SURESI_SN * FPS))
    scene.frame_start = 1
    scene.frame_end = toplam_kare
    scene.frame_set(1)

    scene.use_gravity = True
    scene.gravity = (0.0, 0.0, -9.81)

    kalip = obje_olustur("Kalip_Tava", stl_mesh_olustur(KALIP_STL, "Kalip_Tava"))
    parcalar = hurda_parcalarini_olustur(scene)
    hurda_objeleri = [p for p, *_ in parcalar]

    malzeme_ata(kalip, "Tava_Mat", (0.55, 0.40, 0.22, 1.0), metallic=0.45, roughness=0.40)
    for p in hurda_objeleri:
        malzeme_ata(p, f"{p.name}_Mat", (0.92, 0.28, 0.06, 1.0), metallic=0.35, roughness=0.35)

    kalip_min, kalip_max = sinir_kutusu([kalip])
    hurda_min0, hurda_max0 = sinir_kutusu(hurda_objeleri)
    print("Başlangıç girişimi (interference) kontrolü:")
    baslangic_girisimi_kontrol(kalip, parcalar)

    fizik_kur(scene, kalip, parcalar)

    print("3B çarpışma simülasyonu hesaplanıyor...")
    t_fizik = time.time()
    with bpy.context.temp_override(scene=scene):
        bpy.ops.ptcache.free_bake_all()
        bpy.ops.ptcache.bake_all(bake=True)
    print(f"Fizik bake süresi: {time.time() - t_fizik:.1f} sn")

    sonuc = hareketi_analiz_et(scene, parcalar, kalip_min, kalip_max)

    # Video için özet (ana parça = en büyük alan = Hurda_1)
    ana = sonuc[hurda_objeleri[0].name]
    sikisanlar = [(n, r) for n, r in sonuc.items() if r["sikisma_kare"]]
    ilk_sikisma = min((r["sikisma_kare"] for _, r in sikisanlar), default=None)
    if ana["sikisma_kare"]:
        ref_hiz = ana["sikisma_hiz"]
    elif ana["tahliye_kare"]:
        ref_hiz = ana["hiz"][ana["tahliye_kare"] - 1]
    else:
        ref_hiz = ana["hiz"][-1]

    if SADECE_FIZIK:
        print(f"SADECE_FIZIK: render atlandı. Toplam süre {time.time() - t_bas:.1f} sn")
        return

    # 3D Yörünge izleri (Turkuaz çizgi) - kalıp alanı dışına taşan noktalar kırpılır
    for p in hurda_objeleri:
        noktalar = [k for k in sonuc[p.name]["konum"] if k.z > kalip_min.z - 0.3]
        if len(noktalar) < 2:
            continue
        curve_data = bpy.data.curves.new(f"{p.name}_YorungeCurve", type="CURVE")
        curve_data.dimensions = "3D"
        curve_data.bevel_depth = 0.004
        spline = curve_data.splines.new("POLY")
        spline.points.add(len(noktalar) - 1)
        for i, k in enumerate(noktalar):
            spline.points[i].co = (k.x, k.y, k.z, 1.0)
        yorunge_obj = bpy.data.objects.new(f"{p.name}_Yorunge", curve_data)
        scene.collection.objects.link(yorunge_obj)
        malzeme_ata(yorunge_obj, f"{p.name}_Yorunge_Mat", (0.10, 0.85, 0.95, 1.0), metallic=0.0, roughness=0.2)

    # Işıklandırma ve Arka Plan
    world = bpy.data.worlds.new("AnalizWorld")
    scene.world = world
    if bpy.app.version < (5, 0, 0):
        world.use_nodes = True
    world.color = (0.09, 0.12, 0.18)
    if world.node_tree:
        bg = world.node_tree.nodes.get("Background")
        if bg:
            bg.inputs[0].default_value = (0.09, 0.12, 0.18, 1.0)
            bg.inputs[1].default_value = 1.0

    sun_data = bpy.data.lights.new(name="SunLight", type="SUN")
    sun_data.energy = 3.0
    sun_obj = bpy.data.objects.new("SunLight", sun_data)
    sun_obj.location = (2, -2, 4)
    sun_obj.rotation_euler = (math.radians(35), 0, math.radians(40))
    scene.collection.objects.link(sun_obj)

    area_data = bpy.data.lights.new(name="AreaLight", type="AREA")
    area_data.energy = 600.0
    area_data.size = 3.0
    area_obj = bpy.data.objects.new("AreaLight", area_data)
    area_obj.location = (-1.5, 1.5, 2.5)
    scene.collection.objects.link(area_obj)
    bakis_yonune_hizala(area_obj, (kalip_min + kalip_max) / 2)

    # Kadraj: sabit kalıp + hurdanın başlangıç konumu (yörüngeye göre değil;
    # bake sonrası uzağa düşen parça kadrajı bozmasın)
    kadraj_min = Vector(map(min, kalip_min, hurda_min0))
    kadraj_max = Vector(map(max, kalip_max, hurda_max0))
    odak = (kadraj_min + kadraj_max) / 2
    boyut = (kadraj_max - kadraj_min).length

    panel_x = 500 if TEST_MODU_HIZLI_RENDER else 1000
    panel_y = 370 if TEST_MODU_HIZLI_RENDER else 740
    en_boy = panel_x / panel_y

    # Kamera 1: Ortogonal (üstten)
    cam_orto_data = bpy.data.cameras.new("Cam_Orto")
    cam_orto_data.type = "ORTHO"
    cam_orto = bpy.data.objects.new("Cam_Orto", cam_orto_data)
    cam_orto.location = (odak.x, odak.y, kadraj_max.z + boyut)
    scene.collection.objects.link(cam_orto)
    bakis_yonune_hizala(cam_orto, odak)
    kamerayi_sigdir(cam_orto, kadraj_min, kadraj_max, en_boy, pay=1.06)

    # Kamera 2: İzometrik (gerçek izometri = ortografik, 35.26° yükseklik, 45° azimut)
    cam_izo_data = bpy.data.cameras.new("Cam_Izo")
    cam_izo_data.type = "ORTHO"
    cam_izo = bpy.data.objects.new("Cam_Izo", cam_izo_data)
    cam_izo.location = (odak.x + boyut, odak.y - boyut, odak.z + boyut)
    scene.collection.objects.link(cam_izo)
    bakis_yonune_hizala(cam_izo, odak)
    kamerayi_sigdir(cam_izo, kadraj_min, kadraj_max, en_boy, pay=1.04)

    # Render motoru
    motorlar = [e.identifier for e in scene.render.bl_rna.properties["engine"].enum_items]
    if RENDER_MOTORU.upper() == "WORKBENCH":
        scene.render.engine = "BLENDER_WORKBENCH"
        scene.display.shading.light = "STUDIO"
        scene.display.shading.color_type = "MATERIAL"
        scene.display.shading.show_shadows = True
        scene.display.shading.show_cavity = True
        if hasattr(scene.display.shading, "background_type"):
            scene.display.shading.background_type = "WORLD"
    elif RENDER_MOTORU.upper() == "CYCLES":
        scene.render.engine = "CYCLES"
        scene.cycles.samples = 16 if TEST_MODU_HIZLI_RENDER else 64
    else:
        scene.render.engine = "BLENDER_EEVEE_NEXT" if "BLENDER_EEVEE_NEXT" in motorlar else "BLENDER_EEVEE"
    scene.render.resolution_x = panel_x
    scene.render.resolution_y = panel_y
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"
    scene.render.film_transparent = False

    # Çarpışma hücreleri render'da gizli
    for p in hurda_objeleri:
        for c in p.children:
            c.hide_render = True

    t_render = time.time()
    scene.camera = cam_orto
    scene.render.filepath = os.path.join(orto_klasor, "frame_")
    bpy.ops.render.render(animation=True)

    scene.camera = cam_izo
    scene.render.filepath = os.path.join(izo_klasor, "frame_")
    bpy.ops.render.render(animation=True)
    print(f"Kare render süresi: {time.time() - t_render:.1f} sn")

    # ==========================================================================
    # 4. VIDEO SEQUENCE EDITOR (VSE) İLE ÇİFT GÖRÜNÜŞ + BİLGİ KARTLI MP4
    # ==========================================================================
    vse_sahne = bpy.data.scenes.new(VSE_SAHNE_ADI)
    vse_sahne.sequence_editor_create()
    seq = vse_sahne.sequence_editor
    # Blender 5.0+ 'strips', 3.x/4.x 'sequences' kullanır
    strips = seq.strips if hasattr(seq, "strips") else seq.sequences

    vse_fps = max(8, int(round(FPS * YAVAS_CEKIM_CARPANI)))
    gercek_carpan = vse_fps / FPS
    vse_sahne.render.fps = vse_fps
    VW, VH = (540, 960) if TEST_MODU_HIZLI_RENDER else (1080, 1920)
    vse_sahne.render.resolution_x = VW
    vse_sahne.render.resolution_y = VH
    vse_sahne.render.resolution_percentage = 100
    vse_sahne.frame_start = 1
    vse_sahne.frame_end = toplam_kare

    def efekt(isim, tip, kanal, bas, bit):
        """Blender 5.x: length=..., eski sürümler: frame_end=..."""
        try:
            return strips.new_effect(name=isim, type=tip, channel=kanal, frame_start=bas, length=bit - bas)
        except TypeError:
            return strips.new_effect(name=isim, type=tip, channel=kanal, frame_start=bas, frame_end=bit)

    bg_strip = efekt("ArkaPlan", "COLOR", 1, 1, toplam_kare + 1)
    bg_strip.color = (0.05, 0.09, 0.22)

    def resim_seridi(isim, klasor, kanal, merkez_y_orani):
        dosyalar = [f"frame_{i:04d}.png" for i in range(1, toplam_kare + 1)]
        eksik = [d for d in dosyalar if not os.path.exists(os.path.join(klasor, d))]
        if eksik:
            raise RuntimeError(f"{klasor} içinde {len(eksik)} kare eksik (ilk: {eksik[0]})")
        try:
            s = strips.new_image(name=isim, filepath=os.path.join(klasor, dosyalar[0]), channel=kanal,
                                 frame_start=1, fit_method="ORIGINAL")
        except TypeError:
            s = strips.new_image(name=isim, filepath=os.path.join(klasor, dosyalar[0]), channel=kanal,
                                 frame_start=1)
        for d in dosyalar[1:]:
            s.elements.append(d)
        s.transform.offset_x = 0
        s.transform.offset_y = (merkez_y_orani - 0.5) * VH
        return s

    resim_seridi("OrtoPanel", orto_klasor, 2, 0.69)
    resim_seridi("IzoPanel", izo_klasor, 3, 0.27)

    def yazi_ekle(isim, metin, x, y, boyut, renk=(1, 1, 1, 1), kanal=5, bas=1, bit=toplam_kare + 1):
        t = efekt(isim, "TEXT", kanal, bas, bit)
        t.text = metin
        t.font_size = boyut * VW / 1080
        t.color = renk
        t.location = (x, y)
        if hasattr(t, "wrap_width"):
            t.wrap_width = 0.98
        if hasattr(t, "alignment_x"):
            t.alignment_x = "CENTER"
        elif hasattr(t, "align_x"):
            t.align_x = "CENTER"
        return t

    yazi_ekle("Baslik", "Hurda Tahliye Analizi", 0.5, 0.962, 48, kanal=5)
    yazi_ekle("AltBaslik", f"Aynı simülasyon · {gercek_carpan:.2f}x yavaş çekim · "
              f"{len(parcalar)} hurda parçası", 0.5, 0.932, 28, (0.65, 0.80, 1.0, 1), kanal=6)
    yazi_ekle("EtiketOrto", "Ortogonal görünüş (üstten)", 0.5, 0.897, 28, (0.95, 0.95, 0.95, 1), kanal=7)
    yazi_ekle("EtiketIzo", "İzometrik görünüş", 0.5, 0.473, 28, (0.95, 0.95, 0.95, 1), kanal=8)

    if ilk_sikisma:
        if len(sikisanlar) == len(parcalar):
            uyari = f"TAHLİYE YOK: {len(parcalar)} parça kalıpta kaldı"
        else:
            uyari = f"TAKILDI: {', '.join(n for n, _ in sikisanlar)}"
        uyari += f" (ilk durma {(ilk_sikisma - 1) / FPS:.2f} sn)"
        yazi_ekle("Uyari", uyari,
                  0.5, 0.052, 30, (1.0, 0.35, 0.45, 1), kanal=9, bas=ilk_sikisma, bit=toplam_kare + 1)
    else:
        tahliye_son = max((r["tahliye_kare"] or toplam_kare) for r in sonuc.values())
        yazi_ekle("Durum", "Tüm hurda parçaları kalıptan tahliye oldu",
                  0.5, 0.052, 30, (0.45, 1.0, 0.55, 1), kanal=9, bas=min(tahliye_son, toplam_kare), bit=toplam_kare + 1)

    yazi_ekle(
        "Metrikler",
        f"μ = {SURTUNME_KATSAYISI:.2f} | Tava eğimi {TAVA_EGIMI_DERECE:.0f}° | "
        f"Sac {SAC_KALINLIGI_MM:.1f} mm | Ref. hız {ref_hiz:.2f} m/s",
        0.5, 0.022, 24, (1.0, 1.0, 1.0, 1), kanal=10
    )

    cikti_mp4 = os.path.join(CIKTI_KLASORU, "hurda_analiz_cikti.mp4")
    img = vse_sahne.render.image_settings
    if hasattr(img, "media_type"):           # Blender 5.0+
        img.media_type = "VIDEO"
    img.file_format = "FFMPEG"
    vse_sahne.render.ffmpeg.format = "MPEG4"
    vse_sahne.render.ffmpeg.codec = "H264"
    vse_sahne.render.ffmpeg.constant_rate_factor = "MEDIUM"
    vse_sahne.render.ffmpeg.audio_codec = "NONE"
    vse_sahne.render.filepath = cikti_mp4
    vse_sahne.render.use_file_extension = False
    if os.path.exists(cikti_mp4):
        os.remove(cikti_mp4)

    print(f"MP4 video birleştiriliyor: {cikti_mp4}")
    with bpy.context.temp_override(scene=vse_sahne):
        bpy.ops.render.render(animation=True, scene=vse_sahne.name)
    if not os.path.exists(cikti_mp4):
        # Bazı sürümler kare aralığını dosya adına ekler
        adaylar = [f for f in os.listdir(CIKTI_KLASORU) if f.startswith("hurda_analiz_cikti") and f.endswith(".mp4")]
        if adaylar:
            os.replace(os.path.join(CIKTI_KLASORU, adaylar[0]), cikti_mp4)
    print(f"MP4: {cikti_mp4} ({os.path.getsize(cikti_mp4) / 1e6:.2f} MB)" if os.path.exists(cikti_mp4)
          else "HATA: MP4 oluşmadı!")
    print(f"Tamamlandı! Toplam süre {time.time() - t_bas:.1f} sn")


if __name__ == "__main__":
    main()
