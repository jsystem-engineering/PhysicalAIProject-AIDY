import json
from voice_find_school_llm import get_llm_response

def clean(text):
    text = text.strip()

    if text.startswith("```"):
        lines = text.splitlines()
        lines = lines[1:]
        if lines and lines[-1].strip() == "```":
            lines = lines[:-1]
        text = "\n".join(lines).strip()

    return text


def parse_command(user_input):

    prompt = f"""
Convert user's command to JSON 

Format:
{{"action":"find","object":"cup"}}

Enter:
{user_input}

Output JSON ONLY
"""

    result = get_llm_response(prompt)

    print("[LLM]", result)

    try:
        return json.loads(clean(result))
    except:
        return None

