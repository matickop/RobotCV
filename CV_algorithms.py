from concurrent.futures import ThreadPoolExecutor
import cv2
import numpy as np
from pypylon import pylon
from pypylon import genicam
import time
import ids
import logger
import os

slike = {}
slike_grey = {}
def preload_images() -> tuple[dict[str, np.ndarray], dict[str, np.ndarray]]:
        """
        Prednaloži slike
        """
        slike = {}
        slike_grey = {}
        for fname in os.listdir("zajeta_celotna_slika"):
            img_path = os.path.join("zajeta_celotna_slika", fname)
            img = cv2.imread(img_path)
            grey = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            slike[fname] = img
            slike_grey[fname] = grey
        
        return slike, slike_grey

def preload_images_multiscale(search_dir: str) -> dict[str, dict[str, np.ndarray]]:
        """
        Naloži slike v več resolucijah
        """
        image_cache = {}
        for fname in os.listdir(search_dir):
            fpath = os.path.join(search_dir, fname)
            img = cv2.imread(fpath)
            if img is None:
                continue
            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        
            # Kreiraj image pyramid (različne resolucije)
            image_cache[fname] = {
                'full': gray,
                'half': cv2.resize(gray, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA),
                'quarter': cv2.resize(gray, None, fx=0.1, fy=0.1, interpolation=cv2.INTER_AREA)
            }

        return image_cache

def priprava_referencnih_deskriptorjev(detector_type: str):
    ref_data = {}

    if detector_type == "SIFT":
        search_dir = "slike_brez_rotacije"
        detector = cv2.SIFT_create()

    elif detector_type == "ORB":
        search_dir = "slike_brez_rotacije"
        detector = cv2.ORB_create()

    elif detector_type == "FAST":
        # FAST zazna točke; ORB zanje izračuna binarne deskriptorje.
        search_dir = "zajeta_celotna_slika"
        fast = cv2.FastFeatureDetector_create(
            threshold=10,
            nonmaxSuppression=True
        )
        orb = cv2.ORB_create(nfeatures=1000, fastThreshold=10)

    else:
        raise ValueError(f"Nepodprt detector_type: {detector_type}")

    for filename in os.listdir(search_dir):
        path = os.path.join(search_dir, filename)
        img = cv2.imread(path, cv2.IMREAD_GRAYSCALE)

        if img is None:
            continue

        if detector_type == "FAST":
            kp = fast.detect(img, None)
            kp = sorted(kp, key=lambda point: point.response, reverse=True)[:1000]
            kp, des = orb.compute(img, kp)
        else:
            kp, des = detector.detectAndCompute(img, None)

        ref_data[filename] = (kp, des, img)

    return ref_data

def match_features(cam_img_des, cam_kp, ref_data, matcher_type: str):
    # Dodal sem cam_kp kot vhodni parameter, ker ga RANSAC potrebuje
    best_match = None
    max_good_matches = 0
    best_matches_list = []
    best_ref_kp = None
    best_ref_img = None

    if matcher_type == "HAMMING":
        bf = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=False)
    elif matcher_type == "L2":
        bf = cv2.BFMatcher(cv2.NORM_L2, crossCheck=False)

    for ref_name, (ref_kp, ref_des, ref_img) in ref_data.items():
        if cam_img_des is not None and ref_des is not None:
            matches = bf.knnMatch(cam_img_des, ref_des, k=2)

            good_matches = []
            for m_n in matches:
                # Preverimo, če sta dejansko najdena dva soseda
                if len(m_n) == 2:
                    m, n = m_n
                    if m.distance < 0.75 * n.distance:
                        good_matches.append(m)

            final_score = 0
            current_verified_matches = []

            # RANSAC filter
            if len(good_matches) > 10:
                # PAZI: Uporabi cam_kp (točke s kamere) in ref_kp (točke iz baze)
                src_pts = np.float32([cam_kp[m.queryIdx].pt for m in good_matches]).reshape(-1, 1, 2)
                dst_pts = np.float32([ref_kp[m.trainIdx].pt for m in good_matches]).reshape(-1, 1, 2)

                # Popravek: cv2.findHomography (prej si imel c2...)
                M, mask = cv2.findHomography(src_pts, dst_pts, cv2.USAC_MAGSAC, 5.0)

                if mask is not None:
                    matchesMask = mask.ravel().tolist()
                    final_score = sum(matchesMask)
                    current_verified_matches = [good_matches[i] for i in range(len(good_matches)) if matchesMask[i]]
            
            # Posodabljanje najboljšega rezultata
            if final_score > max_good_matches:
                max_good_matches = final_score
                best_match = ref_name
                best_matches_list = current_verified_matches
                best_ref_kp = ref_kp
                best_ref_img = ref_img

    return best_match, max_good_matches, best_matches_list, best_ref_kp, best_ref_img

def SIFT():
    slike, slike_grey = preload_images()
    ref_data = priprava_referencnih_deskriptorjev("SIFT")

    def sort_key(name):
        if name == "template_prazna.png":
            return (float('inf'), float('inf'))  # push it to the end

        base = os.path.basename(name).replace(".png", "")
        a, b = base.split("_")
        return int(a), int(b)

    img_names = sorted(slike.keys(), key=sort_key)
    st_slike = 54

    start_time = time.perf_counter_ns()/1e6
    sift = cv2.SIFT_create()
    kp, des = sift.detectAndCompute(slike_grey[img_names[st_slike]], None)
    
    best_match, max_good_matches, best_matches, best_ref_kp, best_ref_img = match_features(
    des, kp, ref_data, "L2"
    )

    if best_matches and best_ref_kp is not None:
        # Razlika cam - ref; rezultat zavijemo v območje [-180, 180)
        razlike_kotov = [
            (kp[m.queryIdx].angle - best_ref_kp[m.trainIdx].angle + 180) % 360 - 180
            for m in best_matches
        ]

        # Krožno povprečje pravilno obravnava prehod med 0° in 360°
        koti_rad = np.deg2rad(razlike_kotov)
        kot_rotacije = np.rad2deg(np.arctan2(
            np.mean(np.sin(koti_rad)),
            np.mean(np.cos(koti_rad))
        ))
        print(f"Ocenjeni kot rotacije: {kot_rotacije:.1f}°")
    else:
        print("Kota rotacije ni mogoče oceniti: ni dovolj ujemanj.")

    end_time = time.perf_counter_ns()/1e6
    print(f"SIFT: Best match: {best_match} with {max_good_matches} good matches")
    print(f"SIFT: Time taken for SIFT: {end_time - start_time:.6f} ms")

    slike[img_names[st_slike]] = cv2.drawKeypoints(slike_grey[img_names[st_slike]] ,kp, slike[img_names[st_slike]],flags=cv2.DRAW_MATCHES_FLAGS_DRAW_RICH_KEYPOINTS)
    
    # cv2.imshow("SIFT", slike[img_names[st_slike]])
    # cv2.waitKey(0)


def ORB():
    slike, slike_grey = preload_images()
    ref_data = priprava_referencnih_deskriptorjev("ORB")

    def sort_key(name):
        if name == "template_prazna.png":
            return (float('inf'), float('inf'))  # push it to the end

        base = os.path.basename(name).replace(".png", "")
        a, b = base.split("_")
        return int(a), int(b)

    img_names = sorted(slike.keys(), key=sort_key)
    st_slike = 54
    cam_img = slike_grey[img_names[st_slike]]

    start_time = time.perf_counter_ns()/1e6
    orb = cv2.ORB_create(nfeatures=50, fastThreshold=30)
    kp, des = orb.detectAndCompute(cam_img, None)
    best_match, max_good_matches, best_matches, best_ref_kp, best_ref_img = match_features(des, kp, ref_data, "HAMMING")

    razlike_kotov = []
    for m in best_matches[:30]:
        kot_cam = kp[m.queryIdx].angle
        kot_ref = best_ref_kp[m.trainIdx].angle
        razlika = abs(kot_cam - kot_ref)%360
        razlike_kotov.append(razlika)
    koncni_kot = (np.round(np.median(razlike_kotov)/90)*90)%360
    # print(koncni_kot)
    # print(np.fix(koncni_kot))
    end_time = time.perf_counter_ns()/1e6

    print(f"ORB: Best match: {best_match} with {max_good_matches} good matches")
    print(f"ORB: Time taken for ORB: {end_time - start_time:.6f} ms")
    print(f"ORB: Končni kot: {koncni_kot}")
    #print(razlike_kotov)
    #TUKAJ JE SPREMEMBA: Risanje obeh slik in linij
    # if best_match is not None:
    #     # Narišemo samo prvih 30 najboljših ujemanj (da ni celotna slika prekrita z linijami)
    #     povezana_slika = cv2.drawMatches(
    #         cam_img, kp,                # Slika 1 (Kamera) in točke
    #         best_ref_img, best_ref_kp,  # Slika 2 (Referenca) in točke
    #         best_matches[:30],          # Nariši top 30 ujemanj
    #         None,
    #         flags=cv2.DrawMatchesFlags_NOT_DRAW_SINGLE_POINTS # Ne riši točk, ki nimajo para
    #     )

    #     cv2.imshow("ORB Matching Result", povezana_slika)
    #     cv2.waitKey(0)
    # else:
    #     print("Nobenega ujemanja ni bilo mogoče najti!")

def FAST():
    slike, slike_grey = preload_images()
    ref_data = priprava_referencnih_deskriptorjev("FAST")

    def sort_key(name):
        if name == "template_prazna.png":
            return (float('inf'), float('inf'))  # push it to the end
        base = os.path.basename(name).replace(".png", "")
        a, b = base.split("_")
        return int(a), int(b)

    img_names = sorted(slike.keys(), key=sort_key)
    st_slike = 54

    start_time = time.perf_counter_ns()/1e6
    
    fast = cv2.FastFeatureDetector_create(threshold=10, nonmaxSuppression=True)
    orb_fast = cv2.ORB_create(nfeatures=1000, fastThreshold=10)
    
    # Detekcija na kameri
    cam_img = slike_grey[img_names[st_slike]]
    kp = fast.detect(cam_img, None)
    kp = sorted(kp, key=lambda x: x.response, reverse=True)[:1000] # 1000 najbolsih tock
    kp, des = orb_fast.compute(cam_img, kp)

    best_match, max_good_matches, best_matches, best_ref_kp, best_ref_img = match_features(des, kp, ref_data, "HAMMING")
    
    end_time = time.perf_counter_ns()/1e6
    
    print(f"FAST: Best match: {best_match} with {max_good_matches} good matches")
    print(f"FAST: Time taken for FAST: {end_time - start_time:.4f} ms")

    # TUKAJ JE SPREMEMBA: Risanje obeh slik in linij
    # if best_match is not None:
    #     # Narišemo samo prvih 30 najboljših ujemanj (da ni celotna slika prekrita z linijami)
    #     povezana_slika = cv2.drawMatches(
    #         cam_img, kp,                # Slika 1 (Kamera) in točke
    #         best_ref_img, best_ref_kp,  # Slika 2 (Referenca) in točke
    #         best_matches[:30],          # Nariši top 30 ujemanj
    #         None,
    #         flags=cv2.DrawMatchesFlags_NOT_DRAW_SINGLE_POINTS # Ne riši točk, ki nimajo para
    #     )

    #     cv2.imshow("FAST Matching Result", povezana_slika)
    #     cv2.waitKey(0)
    # else:
    #     print("Nobenega ujemanja ni bilo mogoče najti!")

def template_match_multiscale(top_n: int = 5, 
                              max_workers: int = 28,
                              show: bool = False):
        """
        Multi-scale matching:
        FAZA 1: Matching na 1/5 resoluciji
        FAZA 2: Matching na full resoluciji
        """
        slike, slike_grey = preload_images()
        image_cache = preload_images_multiscale("zajeta_celotna_slika/")

        def sort_key(name):
            if name == "template_prazna.png":
                return (float('inf'), float('inf'))  # push it to the end
            base = os.path.basename(name).replace(".png", "")
            a, b = base.split("_")
            return int(a), int(b)

        img_names = sorted(slike.keys(), key=sort_key)
        template_gray = slike_grey[img_names[54]]
        template_quarter = cv2.resize(template_gray, None, fx=0.1, fy=0.1, 
                                    interpolation=cv2.INTER_AREA)
        start_time = time.perf_counter_ns()/1e6
        coarse_scores = []
        def match_coarse(name):
            """Match na nizki resoluciji"""
            img_quarter = image_cache[name]['quarter']
            res = cv2.matchTemplate(img_quarter, template_quarter, cv2.TM_SQDIFF_NORMED)
            min_val, _, _, _ = cv2.minMaxLoc(res)
            return (name, min_val)
        
        with ThreadPoolExecutor(max_workers=max_workers) as executor:
            coarse_scores = list(executor.map(match_coarse, image_cache.keys()))
                           
            

        # start_time = time.time()
        # for name, img_pyramid in image_cache.items():
        #     img_quarter = img_pyramid['quarter']
            
        #     # Template matching na nizki resoluciji (HITRO!)
        #     res = cv2.matchTemplate(img_quarter, template_quarter, cv2.TM_SQDIFF_NORMED)
        #     min_val, _, _, _ = cv2.minMaxLoc(res)
            
        #     coarse_scores.append((name, min_val))
        
        # Sortiraj in vzemi top N kandidatov
        coarse_scores.sort(key=lambda x: x[1])
        top_candidates = [name for name, score in coarse_scores[:top_n]]

        najboljsi_score = float('inf')
        najboljsa_datoteka = None
            
        def match_full_scale(name):
            """Match na full resoluciji"""
            img_full = image_cache[name]['full']
            res = cv2.matchTemplate(img_full, template_gray, cv2.TM_SQDIFF_NORMED)
            min_val, _, min_loc, _ = cv2.minMaxLoc(res)
            return (name, min_val, min_loc)
        
        # Parallel matching samo na top kandidatih
        with ThreadPoolExecutor(max_workers=max_workers) as executor:
            results = list(executor.map(match_full_scale, top_candidates))
        
        final_scores = [(name, score) for name, score, _ in results]
        final_scores.sort(key=lambda x: x[1])

        # Najdi najboljši rezultat
        for name, score, loc in results:
            if score < najboljsi_score:
                najboljsi_score = score
                najboljsa_datoteka = name

        end_time = time.perf_counter_ns()/1e6
        print(f"Multi-scale template matching: Time taken for multi-scale template matching: {end_time - start_time:.4f} ms")
        print(f"Multi-scale template matching: Najboljša: {najboljsa_datoteka}, score={najboljsi_score:.6f}")
        
        return najboljsa_datoteka, najboljsi_score, coarse_scores[:5], final_scores[:5]



if __name__ == "__main__":
    #test za computer vision
    SIFT()
    ORB()
    template_match_multiscale()
    FAST()