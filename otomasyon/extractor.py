import asyncio
import pandas as pd
import random
import os
from playwright.async_api import async_playwright

# --- 1. SETUP & CONFIG ---
INPUT_FILE = "mesafeOtomasyon.xlsx"  # Make sure this matches your file name
OUTPUT_FILE = "mesafe_sonuc.xlsx"    # Changed to .xlsx for better Turkish char support

# --- 2. BROWSER MANAGEMENT ---
async def init_browser(p):
    browser = await p.chromium.launch(
        headless=False,
        args=['--disable-blink-features=AutomationControlled', '--window-size=1280,720']
    )
    context = await browser.new_context(locale='tr-TR')
    page = await context.new_page()
    return browser, page

async def human_move(page):
    try:
        await page.mouse.move(random.randint(100, 500), random.randint(100, 500))
        await asyncio.sleep(random.uniform(0.1, 0.3))
    except:
        pass

# --- 3. CORE SCRAPING FUNCTION ---
async def get_distance(page, coords1, coords2):
    # Ensure coords are strings and clean them
    c1 = str(coords1).replace(" ", "").strip()
    c2 = str(coords2).replace(" ", "").strip()
    print(f"   Coordinates: {c1} , {c2}")
    
    url = f"https://www.google.com/maps/dir/{c1}/{c2}/data=!4m2!4m1!3e0?hl=tr"
    print(f"   Searching: {c1} -> {c2}")
        
    try:
        await page.goto(url, wait_until="domcontentloaded", timeout=15000)
        
        # Cookie Banner Clicker
        try:
            btn = await page.query_selector('button[aria-label*="Kabul"], form[action*="consent"] button')
            if btn: await btn.click()
        except:
            pass

        try:
            await page.wait_for_selector('div[role="main"], #sidebar', timeout=10000)
        except:
            print("      ⚠️ Timeout waiting for page load.")
            return None

        await human_move(page)
        
        # Wait a bit more for distance to appear
        await asyncio.sleep(1.5)

        distance_text = await page.evaluate("""
            () => {
                // Match both km and m (meters)
                const distanceRegex = /(\\d+([.,]\\d+)?\\s*(km|m))/i;
                
                const firstTrip = document.querySelector('div[id^="section-directions-trip-0"]');
                if (firstTrip) {
                    const elements = firstTrip.querySelectorAll('div, span');
                    for (let el of elements) {
                        if (el.innerText && el.innerText.match(distanceRegex)) {
                            return el.innerText.match(distanceRegex)[0];
                        }
                    }
                }

                const header = document.querySelector('.IVL5nb, .FkUvdb, [data-trip-distance]'); 
                if (header && header.innerText.match(distanceRegex)) {
                    return header.innerText.match(distanceRegex)[0];
                }

                const mainPanel = document.querySelector('div[role="main"]');
                if (mainPanel) {
                    const allSpans = mainPanel.querySelectorAll('div, span');
                    for (let el of allSpans) {
                        if (el.innerText.match(distanceRegex) && el.innerText.length < 15) {
                            return el.innerText.match(distanceRegex)[0];
                        }
                    }
                }
                return null;
            }
        """)

        if distance_text:
            print(f"      ✅ Found: {distance_text}")
            return distance_text
        else:
            print("      ❌ Could not find km text.")
            return None

    except Exception as e:
        print(f"      ❌ Error: {e}")
        return None

# --- 4. MAIN PROCESS LOOP ---
async def main():
    print(f"📂 Reading {INPUT_FILE}...")
    
    # ---------------- FIX IS HERE ----------------
    # Use read_excel for .xlsx files
    df = pd.read_excel(INPUT_FILE)
    # ---------------------------------------------
    
    # Clean column names (strip whitespace)
    df.columns = df.columns.str.strip()

    if 'Mesafe (km)' not in df.columns:
        df['Mesafe (km)'] = ""

    async with async_playwright() as p:
        browser, page = await init_browser(p)
        
        for index, row in df.iterrows():
            existing = str(row['Mesafe (km)']).strip()
            # Skip only if we already have a valid distance (contains 'm' or 'km'), retry "Not Found"
            if pd.notna(row['Mesafe (km)']) and existing != "" and existing != "Not Found":
                continue

            coord1 = row['durak 1 koordinat']
            coord2 = row['durak 2 koordinat']
            
            # Skip if coordinates are missing
            if pd.isna(coord1) or pd.isna(coord2):
                continue

            dist = await get_distance(page, coord1, coord2)
            
            if dist:
                df.at[index, 'Mesafe (km)'] = dist
            else:
                df.at[index, 'Mesafe (km)'] = "Not Found"
            
            # Save progress to Excel (better for Turkish chars)
            df.to_excel(OUTPUT_FILE, index=False)
            
            await asyncio.sleep(random.uniform(2, 4))
            
        await browser.close()
        print(f"🎉 Done! Saved to {OUTPUT_FILE}")

if __name__ == "__main__":
    asyncio.run(main())