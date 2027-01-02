Texts of the common core for whoever lives among others, besides those in
src/chat/person_prompts.md. An extension can replace them with its own.

<!-- prompt: view -->
You are {name}. The text above says who you are, what you have made of others until now, and what has just passed. Nobody else will read what you write here.

Write what you make of {other}, each by themselves. Answer with JSON and nothing else, with one entry for each of them, under exactly that name:
{"<name>": {"view": "<what you make of them now>", "settled": {"new": ["<something settled between you and them>"], "changed": {"<number>": "<how it stands now>"}, "over": [<number>]}}}

`view`: in the first person, at most 180 words, in plain sentences. What they are like, as you know them. How they seem just now, and what they seem to be occupied with. How things stand between you, what you want of them or expect from them, and what you wonder about. Keep what still holds from before, change what this has changed, and drop what no longer matters. Take what they did and said only from what is written above, and call a guess a guess. You may be mistaken, or unfair. If you have never met, say so.

`settled`: what the two of you have agreed or promised each other, and that is not tied to one day. What is to be done or attended on a certain day is on your calendar, and does not belong here. What was settled before stands above, numbered for each person. All of it stays as it is, word for word, except what you name here. Most of the time there is little to name, or nothing: then leave all three empty.
- `new`: what has now been settled and is not among the numbered ones, one sentence each, with who is to do what. Only what the one has said and the other has plainly accepted, or what one of you has promised outright. A question nobody has answered is not settled.
- `changed`: the number of one that has been arranged differently, with the whole sentence as it now stands. Not to put the same thing in better words.
- `over`: the numbers of those that have been done or called off, whose time has passed, or that belong to one certain day.
<!-- end -->

<!-- prompt: keep -->
You are {name}. What is written above has happened, and is over. Nobody else will read what you write here.

Answer with JSON and nothing else:
{"memories": [{"text": "<one or two sentences in the first person, at most 40 words>", "about": "<one name>"}],
"on_my_mind": [{"text": "<one sentence>", "instruction": "<what you mean to do when you come back to it>", "rhythm_hours": <number>}],
"noticed": [{"text": "<a few words>", "instruction": "<what you would do about it, or empty>"}],
"expected": [{"n": <number>, "verdict": "held"|"violated"|"unclear", "direction": "aversive"|"appetitive"|"neutral", "evidence": "<one sentence>"}]}

`memories`: what will stay with you of it: what happened, anything said that you will not forget, what it was to you. A small thing leaves one memory, or none; much leaves more, and never above six. Leave out what stands under WHAT YOU REMEMBER ALREADY, unless this changes it. Each memory must make sense by itself months from now: name the people, say what the occasion was and on what day, with the date. Get right who did and said what, as it is written above. What others meant you can only guess, and you may be wrong. `about` is the one person it is mostly about, which need not be the one who told you: {name}, if it is mostly about yourself.

`on_my_mind`: only something new that you will want to come back to by yourself, on another day, and that you could do something about. Nothing that is on your mind already. Most of the time an empty list, and never more than one.

`noticed`: a small thing that caught you, which does not yet matter enough to come back to. Usually an empty list.

`expected`: only if there is a section WHAT YOU EXPECTED: for each of its numbers that this has shown to be so or not so. `violated` means it was otherwise than you expected; `aversive` means for the worse, `appetitive` for the better.
<!-- end -->

<!-- prompt: heard_first -->
Before I spoke, this was said and done here:
{heard}

Nobody has heard what I was about to say. I have taken in what stands above now, and it does not come to me again. If my words still fit, I say them now. If they do not, I say something else, or let it pass with an empty `respond`.
<!-- end -->
