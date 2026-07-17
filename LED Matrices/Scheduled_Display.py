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

# Fetch index prices using Yahoo Finance with improved error handling
def fetch_index_prices_yfinance():
    indices = [
        {'name': 'DOW', 'symbol': '^DJI'},
        {'name': 'S&P 500', 'symbol': '^GSPC'},
        {'name': 'NASDAQ', 'symbol': '^IXIC'}
    ]
    
    index_data = []
    for index in indices:
        try:
            ticker = yf.Ticker(index['symbol'])
            data = ticker.history(period='5d')  # Fetch 5-day historical data
            print(f"Data for {index['name']}:")
            print(data)
            
            if data.empty:
                print(f"No data available for {index['name']}")
                index_data.append({
                    'text': f"{index['name']}: N/A",
                    'color': (255, 255, 255)
                })
                continue

            # Get the current price from the last row
            current_price = data['Close'].iloc[-1]

            # Check if we have at least 2 rows of data for calculating change
            if len(data) >= 2:
                prev_close = data['Close'].iloc[-2]
                change = current_price - prev_close
                percent_change = (change / prev_close) * 100
                arrow = 'â†‘' if change > 0 else 'â†“'
                color = (0, 255, 0) if change > 0 else (255, 0, 0)
                
                index_data.append({
                    'text': f"{index['name']}: {current_price:.2f} {arrow} ({percent_change:.2f}%)",
                    'color': color
                })
            else:
                # If only one row, just display the current price
                index_data.append({
                    'text': f"{index['name']}: {current_price:.2f}",
                    'color': (255, 255, 255)  # Default color if no change
                })

        except Exception as e:
            print(f"Error fetching data for {index['name']}: {e}")
            index_data.append({
                'text': f"{index['name']}: N/A",
                'color': (255, 255, 255)
            })
    
    return index_data
# Combine all news sources with labels
def get_shuffled_headlines():
    bbc_headlines = fetch_bbc_headlines()
    nyt_headlines = fetch_nyt_headlines()
    wapo_headlines = fetch_washington_post_headlines()

    all_headlines = bbc_headlines + nyt_headlines + wapo_headlines
    random.shuffle(all_headlines)  # Shuffle the headlines to mix sources

    return all_headlines

# Scroll text across the LED matrix with color
def scroll_text(matrix, text, color, font_file = "/usr/share/fonts/10x20.bdf"):
    canvas = matrix.CreateFrameCanvas()
    font = graphics.Font()
    font.LoadFont(font_file)
    text_color = graphics.Color(*color)

    # Dynamically calculate the width of the text in pixels
    text_width = graphics.DrawText(canvas, font, 0, 0, text_color, text)

    pos = canvas.width  # Start position off-screen
    while pos + text_width > 0:  # Ensure text scrolls fully before cutting off
        canvas.Clear()  # Clear the canvas before drawing new text
        graphics.DrawText(canvas, font, pos, 23, text_color, text)
        pos -= 2.5  # Adjust scroll speed if necessary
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
    while True:
        # Fetch data
        headlines = get_shuffled_headlines()
        index_prices = fetch_index_prices_yfinance()

        # Shuffle the data to randomize the order
        random.shuffle(headlines)
        random.shuffle(index_prices)

        # Ensure that we loop through both headlines and stock prices in sequence
        max_len = max(len(headlines), len(index_prices))

        # Alternate between two headlines and one stock price
        i, j = 0, 0
        while i < len(headlines) or j < len(index_prices):
            # Show two random headlines
            if i < len(headlines):
                text = f"{headlines[i]['source']}: {headlines[i]['headline']}"
                scroll_text(matrix, text, color=(80, 80, 255))  # Display headline in blue
                i += 1

            if i < len(headlines):
                text = f"{headlines[i]['source']}: {headlines[i]['headline']}"
                scroll_text(matrix, text, color=(80, 80, 255))  # Display another headline in blue
                i += 1

            # Show one random stock price
            if j < len(index_prices):
                scroll_text(matrix, index_prices[j]['text'], index_prices[j]['color'])  # Display stock price
                j += 1

            # If either list runs out, reshuffle and continue
            if i >= len(headlines):
                headlines = get_shuffled_headlines()
                random.shuffle(headlines)
                i = 0

            if j >= len(index_prices):
                index_prices = fetch_index_prices_yfinance()
                random.shuffle(index_prices)
                j = 0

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

