# -*- coding: utf-8 -*-

import os
import requests
from bs4 import BeautifulSoup
from rgbmatrix import RGBMatrix, RGBMatrixOptions, graphics
import time
import datetime
import feedparser
import sys
import random
import yfinance as yf

# Configuration for the matrix
options = RGBMatrixOptions()
options.rows = 32
options.cols = 64
options.chain_length = 3
options.parallel = 1
options.hardware_mapping = 'adafruit-hat'
options.brightness = 50
options.disable_hardware_pulsing = True
options.gpio_slowdown = 2

# Create the matrix instance
matrix = RGBMatrix(options=options)

# Check if the script is running in test mode
TEST_MODE = '--test' in sys.argv
# Weather cache to store data and timestamp
_weather_cache = {
    "timestamp": 0,
    "data": None
}
_index_cache = {
    "timestamp": 0,
    "data": None
}
def fetch_weather_forecast():
    global _weather_cache
    now = time.time()

    # Only fetch new weather data every 30 minutes (1800 seconds)
    if now - _weather_cache["timestamp"] < 1800 and _weather_cache["data"]:
        return _weather_cache["data"]

    try:
        api_key = "1237cf77ce0fdeb646d03647714c88da"
        city = "Wilton Manors"
        units = "imperial"  # Use "metric" for Celsius
        url = f"http://api.openweathermap.org/data/2.5/forecast?q={city}&appid={api_key}&units={units}"

        response = requests.get(url)
        response.raise_for_status()
        data = response.json()

        forecast = data["list"][0]  # Nearest 3-hour forecast
        temp = forecast["main"]["temp"]
        desc = forecast["weather"][0]["description"].capitalize()
        wind = forecast["wind"]["speed"]

        text = f"Forecast: {desc}, {temp:.0f}°F, Wind {wind:.0f} mph"
        color = (255, 255, 0)  # Yellow

        _weather_cache = {
            "timestamp": now,
            "data": {'text': text, 'color': color}
        }

        return _weather_cache["data"]

    except Exception as e:
        print(f"Error fetching weather: {e}")
        return {'text': "Weather: N/A", 'color': (128, 128, 128)}
    
# Fetch latest BBC headlines
def fetch_bbc_headlines():
    headlines = []
    feed = feedparser.parse("http://feeds.bbci.co.uk/news/rss.xml")
    for entry in feed.entries[:5]:
        headlines.append({'source': 'BBC', 'headline': entry.title})
    return headlines

# Fetch latest NYT headlines
def fetch_nyt_headlines():
    headlines = []
    feed = feedparser.parse("https://rss.nytimes.com/services/xml/rss/nyt/HomePage.xml")
    for entry in feed.entries[:5]:
        headlines.append({'source': 'NYT', 'headline': entry.title})
    return headlines

# Fetch latest Washington Post headlines
def fetch_washington_post_headlines():
    headlines = []
    feed = feedparser.parse("http://feeds.washingtonpost.com/rss/national")
    for entry in feed.entries[:5]:
        headlines.append({'source': 'WaPo', 'headline': entry.title})
    return headlines

def fetch_index_prices_yfinance():
    global _index_cache
    now = time.time()

    # Only fetch new stock data every 15 minutes (900 seconds)
    if now - _index_cache["timestamp"] < 900 and _index_cache["data"]:
        return _index_cache["data"]

    symbols = ['^DJI', '^GSPC', '^IXIC']
    names   = ['DOW',   'S&P 500', 'NASDAQ']

    try:
        data = yf.download(
            symbols,
            period='5d',
            group_by='ticker'
        )

        index_data = []

        for name, sym in zip(names, symbols):
            try:
                df = data[name] if name in data else data[sym]
                if df.empty:
                    raise ValueError("No data")

                current_price = df['Close'].iloc[-1]
                prev_close = df['Close'].iloc[-2] if len(df) >= 2 else None

                if prev_close is not None:
                    change     = current_price - prev_close
                    pct_change = (change / prev_close) * 100
                    arrow      = '↑' if change > 0 else '↓'
                    color      = (0, 255, 0) if change > 0 else (255, 0, 0)
                    text       = f"{name}: {current_price:.2f} {arrow} ({pct_change:.2f}%)"
                else:
                    color = (255, 255, 255)
                    text  = f"{name}: {current_price:.2f}"

                index_data.append({'text': text, 'color': color})

            except Exception as e:
                print(f"Error fetching data for {name}: {e}")
                index_data.append({'text': f"{name}: N/A", 'color': (255, 255, 255)})

        # Store in cache
        _index_cache = {
            "timestamp": now,
            "data": index_data
        }

        return index_data

    except Exception as e:
        print(f"YFinance failed entirely: {e}")
        return [
            {'text': "DOW: N/A", 'color': (255, 255, 255)},
            {'text': "S&P 500: N/A", 'color': (255, 255, 255)},
            {'text': "NASDAQ: N/A", 'color': (255, 255, 255)},
        ]

# Combine all news sources with labels
def get_shuffled_headlines():
    bbc_headlines = fetch_bbc_headlines()
    nyt_headlines = fetch_nyt_headlines()
    wapo_headlines = fetch_washington_post_headlines()

    all_headlines = bbc_headlines + nyt_headlines + wapo_headlines
    random.shuffle(all_headlines)  # Shuffle the headlines to mix sources

    return all_headlines

# Scroll text across the LED matrix with color
def scroll_text(matrix, text, color, font_file = "/usr/share/fonts/X11/misc/10x20.bdf"):
    try:
        os.sched_setaffinity(0, {3})  # Pin *just this display update loop* to core 3
        print("Matrix output pinned to CPU core 3.")
    except Exception as e:
        print(f"Failed to pin matrix display thread: {e}")

    canvas = matrix.CreateFrameCanvas()
    font = graphics.Font()
    font.LoadFont(font_file)
    text_color = graphics.Color(*color)

    # Dynamically calculate the width of the text in pixels
    text_width = graphics.DrawText(canvas, font, 0, 0, text_color, text)

    pos = canvas.width  # Start position off-screen
    while pos + text_width > 0:  # Ensure text scrolls fully before cutting off
        canvas.Clear()
        graphics.DrawText(canvas, font, pos, 23, text_color, text)
        pos -= 2.5
        matrix.SwapOnVSync(canvas)
        time.sleep(0.025)

# Function to check if it's between 8:00 AM and 9:00 AM
def within_time_range():
    if TEST_MODE:
        return True  # Always return True in test mode
    now = datetime.datetime.now()
    
    # Set the start and end time for display (8:00 AM to 9:00 AM)
    start_time = now.replace(hour=8, minute=0, second=0, microsecond=0)
    end_time = now.replace(hour=9, minute=0, second=0, microsecond=0)
    
    return start_time <= now <= end_time

# Main function to display alternating content
def display_content(matrix):
    # Initial data fetch
    headlines = get_shuffled_headlines()
    index_prices = fetch_index_prices_yfinance()
    weather = fetch_weather_forecast()

    i = j = 0
    cycle_index = 0

    while True:
        # Cycle pattern: weather → headline → headline → index → repeat
        if cycle_index % 4 == 0:
            weather = fetch_weather_forecast()  # Refresh weather if needed
            scroll_text(matrix, weather['text'], weather['color'])

        elif cycle_index % 4 == 1 or cycle_index % 4 == 2:
            if i >= len(headlines):
                headlines = get_shuffled_headlines()
                i = 0
            headline = f"{headlines[i]['source']}: {headlines[i]['headline']}"
            scroll_text(matrix, headline, (80, 80, 255))
            i += 1

        elif cycle_index % 4 == 3:
            if j >= len(index_prices):
                index_prices = fetch_index_prices_yfinance()
                j = 0
            scroll_text(matrix, index_prices[j]['text'], index_prices[j]['color'])
            j += 1

        cycle_index += 1

# Main loop
if __name__ == "__main__":
    try:
        while True:
            # Check the current time
            if within_time_range():
                print("It's within the specified time range or in test mode. Starting the display...")
                display_content(matrix)
            else:
                print("Waiting for the next time window...")
                time.sleep(60)  # Check the time every minute
    
    except KeyboardInterrupt:
        print("Exiting...")