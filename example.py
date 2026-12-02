from openai import OpenAI
client = OpenAI(api_key='$OPENAI_API_KEY')

response = client.responses.create(
    model="gpt-4o",
    input=[
        {
            "role": "user",
            "content": "Where is the capital of Korea?"
        }
    ]
)

print(response.output_text)
