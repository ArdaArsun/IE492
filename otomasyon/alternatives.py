import asyncio
import re
import random
from typing import List, Dict, Optional, Tuple
from playwright.async_api import async_playwright
from urllib.parse import quote, unquote
from logger import logger  # Importing the centralized logger

# Global persistent browser state
_playwright = None
_browser = None
_context = None
_page = None
_creation_loop = None  # <--- NEW: Tracks which loop created the browser

class GeocodeResult:
    def __init__(self, success: bool, lat: Optional[float], lng: Optional[float], 
                 maps_link: str, place_name: str, confidence: float = 0.0,
                 place_info: Optional[Dict] = None, alternatives: Optional[List[Dict]] = None):
        self.success = success
        self.latitude = lat
        self.longitude = lng
        self.google_maps_link = maps_link
        self.place_name = place_name
        self.confidence = confidence
        self.place_info = place_info or {}
        self.alternatives = alternatives or []
    
    def to_dict(self) -> Dict:
        return {
            'success': self.success,
            'latitude': self.latitude,
            'longitude': self.longitude,
            'google_maps_link': self.google_maps_link,
            'place_name': self.place_name,
            'confidence': self.confidence,
            'place_info': self.place_info,
            'alternatives': self.alternatives
        }

async def human_move(page, start_x, start_y, end_x, end_y, steps=25):
    """
    Moves the mouse from start to end in a realistic human arc (Bezier Curve).
    """
    # 1. Create two random "control points" that pull the line into a curve
    # Control Point 1 (pulls start)
    cp1_x = start_x + random.uniform(-100, 100)
    cp1_y = start_y + random.uniform(-100, 100)
    
    # Control Point 2 (pulls end)
    cp2_x = end_x + random.uniform(-100, 100)
    cp2_y = end_y + random.uniform(-100, 100)

    # 2. Calculate the path along the curve
    path = []
    for i in range(steps + 1):
        t = i / steps
        # Cubic Bezier Formula
        # B(t) = (1-t)^3*P0 + 3*(1-t)^2*t*P1 + 3*(1-t)*t^2*P2 + t^3*P3
        x = ((1-t)**3 * start_x) + (3 * (1-t)**2 * t * cp1_x) + (3 * (1-t) * t**2 * cp2_x) + (t**3 * end_x)
        y = ((1-t)**3 * start_y) + (3 * (1-t)**2 * t * cp1_y) + (3 * (1-t) * t**2 * cp2_y) + (t**3 * end_y)
        path.append((x, y))

    # 3. Execute the move
    for point in path:
        await page.mouse.move(point[0], point[1])
        # Variable speed: Fast in middle, slow at ends (Simple easing)
        # We sleep less in the middle of the array
        if steps * 0.2 < path.index(point) < steps * 0.8:
            await asyncio.sleep(random.uniform(0.001, 0.01)) # Fast
        else:
            await asyncio.sleep(random.uniform(0.01, 0.03)) # Slow (Aiming)

async def _init_browser():
    global _playwright, _browser, _context, _page, _creation_loop
    
    # --- FIX: Get the CURRENT event loop ---
    current_loop = asyncio.get_running_loop()
    
    # If we have a browser, but it belongs to an old/dead loop, discard it.
    if _browser and _creation_loop and _creation_loop != current_loop:
        # print("♻️ Detected stale Event Loop (Celery Task Switch). Resetting Browser...")
        _playwright = None
        _browser = None
        _context = None
        _page = None
    # ---------------------------------------
    
    if _browser:
        return

    # Mark this new browser as belonging to the current loop
    _creation_loop = current_loop 

    user_agents = [
        'Mozilla/5.0 (Windows NT 10.0; Win64; x64)...',
        'Mozilla/5.0 (Macintosh; Intel Mac OS X 10_15_7)...',
        'Mozilla/5.0 (X11; Linux x86_64)...'
    ]
    _playwright = await async_playwright().start()
    _browser = await _playwright.chromium.launch(
        headless=False,
        slow_mo=50,
        args=[
            '--no-sandbox',
            '--disable-dev-shm-usage',
            '--disable-gpu',
            '--disable-blink-features=AutomationControlled',
            '--disable-extensions',
            '--window-size=1400,1000'
        ]
    )
    
    _context = await _browser.new_context(
        user_agent=random.choice(user_agents),
        viewport={'width': 1400, 'height': 1000},
        locale='tr-TR'
    )
    
    _page = await _context.new_page()
    
    await _page.add_init_script("""
        Object.defineProperty(navigator, 'webdriver', { get: () => undefined });
        window.chrome = { runtime: {} };
    """)
    

async def _extract_coordinates_from_url(page) -> Tuple[Optional[float], Optional[float], float]:
    """Parse lat/lng from the current Google Maps URL."""
    try:
        result = await page.evaluate("""
            () => {
                const url = window.location.href;
                
                // STRATEGY 1: Precise Entity Coordinates (!3d and !4d) [HIGHEST PRIORITY]
                // These parameters usually appear in the 'data' string for a specific place
                // Example: ...!8m2!3d48.8583701!4d2.2944813...
                const dataMatch = url.match(/!3d(-?\\d+(?:\\.\\d+)?)!4d(-?\\d+(?:\\.\\d+)?)/);
                if (dataMatch) {
                    return {
                        lat: parseFloat(dataMatch[1]),
                        lng: parseFloat(dataMatch[2]),
                        type: 'PRECISE_DATA_PARAM',
                        confidence: 0.99
                    };
                }

                // STRATEGY 2: Generic "@lat,lng" (Viewport Center) [LOWER PRIORITY]
                // This is the camera center. It might be slightly off from the pin.
                const genericMatch = url.match(/@(-?\\d+(?:\\.\\d+)?),(-?\\d+(?:\\.\\d+)?),/);
                if (genericMatch) {
                    return {
                        lat: parseFloat(genericMatch[1]),
                        lng: parseFloat(genericMatch[2]),
                        type: 'VIEWPORT_CENTER',
                        confidence: 0.85  // Lower confidence because it's just the camera center
                    };
                }

                return null;
            }
        """)

        if result and result.get('lat') is not None and result.get('lng') is not None:
            lat = result['lat']
            lng = result['lng']
            confidence = result.get('confidence', 0.0)
            logger.info(f"🌐 Coordinates Found [{result['type']}]: {lat}, {lng} (Conf: {confidence})")
            return lat, lng, confidence

        logger.info("❌ No valid coordinates in URL")
        return None, None, 0.0

    except Exception as e:
        logger.error(f"⚠️ URL extraction error: {str(e)[:80]}")
        return None, None, 0.0

def _safe_format_coords(lat: Optional[float], lng: Optional[float]) -> str:
    """🔒 SAFE coordinate formatting - handles None"""
    if lat is not None and lng is not None:
        return f"{lat:.6f}, {lng:.6f}"
    return "No coords"

def parse_time_str(time_text: str) -> int:
    """
    Parses '1 hr 25 min' or '45 min' into integer minutes.
    """
    if not time_text:
        return -1
        
    total_minutes = 0
    text = time_text.lower().replace('.', '').replace(',', '')
    parts = text.split()
    
    for i, part in enumerate(parts):
        try:
            val = int(part)
            # Look ahead for unit
            if i + 1 < len(parts):
                unit = parts[i+1]
                if 'saat' in unit or 'hr' in unit:
                    total_minutes += val * 60
                elif 'dak' in unit or 'min' in unit:
                    total_minutes += val
        except ValueError:
            continue
            
    return total_minutes

async def get_transit_time_from_coords(lat1: float, lng1: float, lat2: float, lng2: float) -> int:
    global _page
    await _init_browser()
    
    # 1. Construct URL with Coordinates and Transit Mode (!3e3)
    # data=!4m2!4m1!3e3 forces Public Transport mode
    url = f"https://www.google.com/maps/dir/{lat1},{lng1}/{lat2},{lng2}/data=!4m2!4m1!3e3?hl=tr"
    
    try:
        # Navigate
        await _page.goto(url, wait_until="domcontentloaded")
        
        # 2. Random small mouse movement to look human (using your existing function)
        # This helps 'wake up' the page interactions
        await human_move(_page, 100, 100, 300, 300, steps=10)

        # 3. Wait for the primary trip time to appear
        # We look for the trip summary section.
        try:
            # Wait specifically for a duration element
            selector = 'div[data-test-id="section-directions-trip-duration"], .FkUvdb, [class*="trip-duration"]'
            await _page.wait_for_selector(selector, timeout=8000)
        except:
            print(f"   ⚠️ No route found or timeout for {lat1},{lng1} -> {lat2},{lng2}")
            return -1

        # 4. Extract the text using JS
        time_text = await _page.evaluate("""
            () => {
                // Try to find the first large time display (Best Route)
                let element = document.querySelector('div[data-test-id="section-directions-trip-duration"]');
                
                // Fallback for different HTML versions
                if (!element) element = document.querySelector('.FkUvdb'); // Common obfuscated class
                if (!element) element = document.querySelector('.section-directions-trip-duration');
                
                return element ? element.innerText : null;
            }
        """)

        if time_text:
            minutes = parse_time_str(time_text)
            print(f"   ⏱️ Time: {time_text} -> {minutes} mins")
            return minutes
        
        return -1

    except Exception as e:
        print(f"   ❌ Error: {e}")
        return -1
 
async def _extract_place_details(page) -> Dict:
    """
    Extracts only Rating, Review Count, and Category using robust ARIA labels.
    Skips Address and Comments.
    """
    try:
        data = await page.evaluate("""
            () => {
                const info = {
                    rating: null,
                    review_count: null,
                    category: null
                };

                // STRATEGY 1: Get Rating & Count from Accessibility Label (Most Robust)
                // We look for the element containing "stars" or "yıldız" (Turkish support)
                const starContainer = document.querySelector('[aria-label*="stars"], [aria-label*="yıldız"]');
                
                if (starContainer) {
                    const label = starContainer.getAttribute('aria-label'); 
                    // Example Label: "4,5 yıldız, 1.432 inceleme" OR "4.5 stars 1,432 reviews"
                    
                    // Regex: Find the first number (Rating) and the second large number (Count)
                    // We look for digits that might contain dots or commas
                    const matches = label.match(/([\d.,]+).*?([\d.,]+)/);
                    
                    if (matches && matches.length >= 3) {
                        info.rating = matches[1];
                        info.review_count = matches[2];
                    }
                }

                // FALLBACK: If Aria label strategy fails, try visual classes
                if (!info.rating) {
                    const ratingEl = document.querySelector('.MW4etd, .fontDisplayLarge');
                    if (ratingEl) info.rating = ratingEl.innerText;
                }
                
                if (!info.review_count) {
                    // Look for text that looks like "(1.432)"
                    const spans = Array.from(document.querySelectorAll('span'));
                    const countSpan = spans.find(s => /^\([\d.,]+\)$/.test(s.innerText.trim()));
                    if (countSpan) {
                        info.review_count = countSpan.innerText.replace(/[()]/g, '').trim();
                    }
                }

                // STRATEGY 2: Get Category
                // The category is usually a button that triggers a search for that category
                const catBtn = document.querySelector('button[jsaction*="category"]');
                if (catBtn) {
                    info.category = catBtn.innerText;
                } else {
                    // Fallback to specific class
                    const catEl = document.querySelector('.DkEaL'); 
                    if (catEl) info.category = catEl.innerText;
                }

                return info;
            }
        """)
        return data
    except Exception as e:
        logger.error(f"Error extracting details: {e}")
        return {}
    
async def geocode_place(place_name: str) -> GeocodeResult:
    global _page

    await _init_browser() 

    logger.info(f"Searching: {place_name}")

    encoded_query = quote(place_name)
    search_url = f"https://www.google.com/maps/search/{encoded_query}"

    await _page.goto(search_url, wait_until="domcontentloaded")

    # --- STATE MACHINE LOOP ---
    max_retries = 15 
    found_coords = None
    google_maps_link = ""
    final_place_name = place_name 

    # NEW: Store alternatives here
    found_alternatives = [] 

    for i in range(max_retries):
        current_url = _page.url
        logger.debug(f"🔄 State Check [{i+1}]: {current_url[:60]}...")

        # STATE 1: DIRECT HIT (We are on a specific Place page)
        if "/maps/place/" in current_url:
            google_maps_link = current_url
            logger.success("Place page detected. Extracting coordinates...")
            
            # --- NEW: Wait a moment for the sidebar details to load ---
            try:
                # Wait for the main header (Name) or Rating to be visible
                await _page.wait_for_selector('.DUwDvf, .MW4etd', timeout=3000)
            except:
                pass # Proceed anyway if it times out
            
            # --- NEW: Extract Detail Info (Comments, Rating, etc.) ---
            place_details = await _extract_place_details(_page)
            if place_details:
                logger.info(f"   📝 Details found: {place_details['rating']} stars ({place_details['review_count']})")
            
            # (Your existing Name Extraction Logic...)
            try:
                parts = current_url.split("/maps/place/")
                if len(parts) > 1:
                    raw_name_part = parts[1].split("/")[0]
                    extracted = unquote(raw_name_part).replace("+", " ")
                    if extracted and "@" not in extracted:
                        final_place_name = extracted
            except Exception as e:
                pass

            # Attempt to extract coords
            lat, lng, conf = await _extract_coordinates_from_url(_page)
            if lat is not None:
                found_coords = (lat, lng, conf)
                
                # --- NEW: Save the extracted details to the Result ---
                # We save it to a variable we will use later
                final_place_info = place_details 
                
                break # EXIT LOOP

        # STATE 2: SEARCH LIST (We are on a list of results)
        elif "/maps/search/" in current_url:
            
            # STEP 1: JS to FIND Top 3 Organic Results
            scan_result = await _page.evaluate("""
                () => {
                    const adKeywords = ['sponsor', 'reklam', 'ad', 'ücretli'];
                    // Select list items (Nv2PK is the container class for results)
                    const results = document.querySelectorAll('.Nv2PK, [role="article"]');
                    
                    if (results.length === 0) return { status: 'LOADING' };

                    let candidates = [];
                    let organicCount = 0;

                    for (let result of results) {
                        const text = result.innerText.toLowerCase();
                        
                        // Skip Ads
                        if (adKeywords.some(kw => text.includes(kw))) continue; 
                        
                        // Find the main link (usually class 'hfpxzc')
                        const linkEl = result.querySelector('a[href*="/place/"]');
                        if (!linkEl) continue;

                        organicCount++;

                        // Extract basic info for the alternative
                        let name = result.getAttribute('aria-label') || result.innerText.split('\\n')[0];
                        let href = linkEl.getAttribute('href');
                        
                        // Only add to candidates list if we haven't found 3 yet
                        if (candidates.length < 3) {
                            candidates.push({
                                index: organicCount,
                                name: name,
                                href: href
                            });
                        }

                        // MARK THE FIRST ONE for clicking (Target for the bot)
                        if (candidates.length === 1) {
                            linkEl.setAttribute('data-target-click', 'true');
                        }

                        if (candidates.length >= 3) break;
                    }

                    if (candidates.length > 0) {
                        return { status: 'FOUND', candidates: candidates };
                    }
                    return { status: 'NO_MATCH' };
                }
            """)

            status = scan_result.get('status')

            if status == 'FOUND':
                # Save the alternatives (excluding the 1st one which we will click)
                candidates = scan_result.get('candidates', [])
                
                # We store all candidates temporarily
                # We will process candidates[1] and candidates[2] as alternatives
                for cand in candidates:
                    # Parse Lat/Lng from href string for alternatives
                    # Format usually: ...!3d41.025!4d28.974...
                    alt_lat, alt_lng = None, None
                    try:
                        import re
                        lat_match = re.search(r'!3d(-?\d+\.\d+)', cand['href'])
                        lng_match = re.search(r'!4d(-?\d+\.\d+)', cand['href'])
                        if lat_match and lng_match:
                            alt_lat = float(lat_match.group(1))
                            alt_lng = float(lng_match.group(1))
                    except:
                        pass

                    found_alternatives.append({
                        'name': cand['name'],
                        'link': cand['href'],
                        'latitude': alt_lat,
                        'longitude': alt_lng,
                        'rank': cand['index']
                    })

                logger.info(f"   🎯 Found {len(found_alternatives)} organic candidates. Clicking #1...")
                
                # --- CLICK LOGIC FOR #1 (Kept exactly as your original valid logic) ---
                try:
                    locator = _page.locator('[data-target-click="true"]').first
                    box = await locator.bounding_box()
                    
                    if box:
                        start_x = 100 
                        start_y = 100 
                        target_x = box['x'] + random.uniform(10, box['width'] - 10)
                        target_y = box['y'] + random.uniform(10, box['height'] - 10)
                        
                        await human_move(_page, start_x, start_y, target_x, target_y, steps=30)
                        await _page.wait_for_timeout(random.uniform(200, 500))
                        await _page.mouse.down()
                        await _page.wait_for_timeout(random.uniform(60, 140))
                        await _page.mouse.up()
                        
                        logger.info("   🖱️ Curved click performed on Primary result.")
                        await _page.wait_for_timeout(2000)
                        continue # Loops back to check if URL changed to /place/
                except Exception as e:
                    logger.error(f"   ⚠️ Click error: {str(e)[:80]}")
                    await _page.wait_for_timeout(1000)

            elif status == 'LOADING':
                await _page.wait_for_timeout(1000)

            elif status == 'NO_MATCH':
                logger.warning("   ⚠️ No organic results found yet.")
                
        await _page.wait_for_timeout(1000)

    # --- FINAL RESULT COMPILATION ---
    lat, lng, confidence = found_coords if found_coords else (None, None, 0.0)

    if not google_maps_link:
        maps_link = f"https://www.google.com/maps/place/{lat},{lng}" if lat else search_url
    else:
        maps_link = google_maps_link

    # Separate Primary from Alternatives
    # The first item in found_alternatives corresponds to the one we clicked. 
    # The rest are actual alternatives.
    final_alternatives = found_alternatives[1:] if len(found_alternatives) > 1 else []

    result = GeocodeResult(
        success=bool(lat),
        lat=lat, lng=lng,
        maps_link=maps_link,
        place_name=final_place_name,
        confidence=confidence,
        place_info=final_place_info if found_coords else {},
        alternatives=final_alternatives # <--- Now populated
    )

    status_icon = "✅" if result.success else "❌"
    logger.info(f"   {status_icon} Final: {result.latitude}, {result.longitude} (Alternatives: {len(result.alternatives)})")

    return result

def geocode_place_sync(place_name: str) -> GeocodeResult:
    return asyncio.run(geocode_place(place_name))


async def cleanup_browser():
    global _browser
    if _browser:
        await _browser.close()


if __name__ == "__main__":
    test_name = "Salt"
    result = asyncio.run(geocode_place(test_name))
    
    print(f"Main Result: {result.place_name} ({result.latitude}, {result.longitude})")
    print(result.place_info)
    # print("\nAlternatives found:")
    # for alt in result.alternatives:
    #     print(f"- {alt['name']}")
    #     print(f"  Coords: {alt['latitude']}, {alt['longitude']}")
    #     print(f"  Link: {alt['link']}\n")